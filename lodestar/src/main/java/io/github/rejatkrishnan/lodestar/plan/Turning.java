package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.control.DriveModel;
import java.util.Arrays;

/**
 * Works out how a robot should turn on its way, so that it gets there sooner.
 *
 * <p>A mecanum robot is fastest when it drives exactly ahead, back or to a side. A few degrees off, its rollers have to turn as well, and it
 * loses a tenth of its speed. Halfway between two of these directions, it loses almost a third. So on a long straight stretch it is worth
 * turning a little first. It also gets closer around a corner when one of its sides looks there, and not one of its own corners. A robot with
 * plain wheels always faces its way, see {@link Net}.
 *
 * <p>So the way is cut into stages. At the end of each, the robot can face one of many headings. For each of them, this remembers how soon
 * the robot can be there facing that way, and which heading before leads to it. At the goal, that gives the quickest of all.
 */
final class Turning {
    /** The length of a stage in inches, and the steps between the headings. */
    private static final double STAGE = 5, STEP = Math.toRadians(15);

    /** On one stage it may turn by one step and so much of another one, or by so many times as many as it needs on average. */
    private static final double A_BIT = 0.53, HURRY = 1.3;

    /** Where the way bends less than this per inch, the robot may face exactly along it, if it is less than so far off. */
    private static final double STRAIGHT = 0.01, ALMOST = STEP / 2;

    /** So far it may turn beyond the headings at both ends of its way. If it goes faster where a camera looks, it may turn to look there. */
    private static final double BEYOND = Math.toRadians(45), LOOKS = Math.toRadians(180);

    /** So many steps it may turn on one stage then. */
    private static final double TURNS_TO_LOOK = 3;

    /** A camera has to look at the floor that the robot gets to so many inches later. */
    private static final double AHEAD = 40;

    /** To look closer, it cuts a stage into so many pieces. */
    private static final int PIECES = 4;

    /** What it costs to come too close to something, in seconds, and for each inch of that. */
    private static final double TOO_CLOSE = 0.3, PER_INCH = 1;

    /** Close to its start and its goal it is slow anyway. But with so much weight it still wants to be able to go fast there. */
    private static final double FAST_ANYWAY = 0.8;

    /** Of its hardest push it gets about this much for getting faster. */
    private static final double GETS = 0.8;

    /** Friction holds against these volts that would turn a wheel. */
    private static final double STICKS = 0.4;

    private static final double NEVER = 1e9;

    private final DriveModel m;
    private final double volts, fastest, grip, push;
    private final Caution caution; // or null

    /** About how long the way takes that was planned last, in seconds. Too little room counts as time, too. */
    double seconds;

    /** Whether it looks closer at the first and the last inches. It only has to where the robot turns right next to something. */
    boolean looksCloser;

    /** @param grip how hard the robot may take a bend, in in/s^2 */
    Turning(DriveModel model, double volts, double grip, Caution caution) {
        this.m = model;
        this.caution = caution;
        this.volts = volts;
        this.grip = grip;
        fastest = Math.max(model.topSpeedForward(volts), model.topSpeedStrafe(volts));
        push = GETS * Math.min(model.maxAccelX, model.maxAccelY);
    }

    /** Knows how much room the robot needs on its way. */
    interface Room {
        /**
         * By how many inches it is too close to something at a place that is so many inches from the start, facing with this cosine and sine, or 0.
         */
        double lacks(double distance, double x, double y, double c, double s);
    }

    /**
     * The heading at each point of a way.
     *
     * @param s how many inches each point is from the start
     * @param from the heading at the start, and {@code turn} how far the robot turns from there to the goal, both in radians
     * @param speed how fast the robot already is at the start
     */
    double[] plan(double[] x, double[] y, double[] s, double from, double turn, double speed, Room room) {
        int points = x.length;
        double length = s[points - 1];
        int stages = Math.max(2, (int) Math.round(length / STAGE));
        double beyond = caution == null ? BEYOND : LOOKS;
        int below = (int) Math.ceil((beyond - Math.min(0, turn)) / STEP);
        int n = below + (int) Math.ceil((beyond + Math.max(0, turn)) / STEP) + 1, goal = below + (int) Math.round(turn / STEP);
        double most = STEP * (A_BIT + Math.max(caution == null ? 1 : TURNS_TO_LOOK, Math.ceil(HURRY * Math.abs(turn) / STEP / stages)));

        // The point at the end of each stage, and the headings that the robot can have there.
        int[] ends = new int[stages + 1];
        double[][] faces = new double[stages + 1][n];
        for (int i = 1, p = 0; i <= stages; i++) {
            while (p + 1 < points && s[p] < length * i / stages) p++;
            ends[i] = p;
        }
        for (int i = 0; i <= stages; i++) {
            double way = way(x, y, ends[i]);
            boolean straight = i > 0 && i < stages && Math.abs(bend(x, y, ends[i])) < STRAIGHT;
            for (int k = 0; k < n; k++) {
                faces[i][k] = from + (k - below) * STEP;
                double off = way - faces[i][k];
                off -= Math.PI / 2 * Math.round(off / (Math.PI / 2));
                if (straight && Math.abs(off) < ALMOST) faces[i][k] += off;
            }
        }
        faces[stages][goal] = from + turn;

        double[] soon = new double[n], next = new double[n];
        byte[][] before = new byte[stages + 1][n];
        Arrays.fill(soon, NEVER);
        soon[below] = 0;
        for (int i = 1; i <= stages; i++) {
            int end = ends[i], middle = (ends[i - 1] + end) / 2;
            double inches = Math.max(1e-6, s[end] - s[ends[i - 1]]), bends = bend(x, y, middle), way = way(x, y, middle);
            double top = Math.min(fastest, Math.sqrt(grip / Math.max(1e-6, Math.abs(bends))));
            double can = Math.sqrt(2 * push * Math.max(0.5, Math.min(s[middle] + speed * speed / (2 * push), length - s[middle])));
            boolean last = i == stages, closer = looksCloser && (i == 1 || last);
            Arrays.fill(next, NEVER);
            double looks = caution == null ? way : wayTo(x, y, s, middle, AHEAD);
            for (int k = 0; k < n; k++) {
                if (last && k != goal) continue;
                double face = faces[i][k], close = Double.NaN;
                for (int j = 0; j < n; j++) {
                    double turns = face - faces[i - 1][j];
                    if (soon[j] >= NEVER || Math.abs(turns) > most) continue;
                    if (Double.isNaN(close) || closer) {
                        double less = last ? 0 : room.lacks(s[end], x[end], y[end], Math.cos(face), Math.sin(face));
                        if (closer) less = Math.max(less, between(x, y, s, ends[i - 1], end, face - turns, face, room));
                        close = less > 0 ? TOO_CLOSE + PER_INCH * less : 0;
                    }
                    double goes = way - face + turns / 2, allowed = caution == null ? top : Math.min(top, caution.fastest(goes + looks - way));
                    double v = speed(allowed, goes, bends, turns / inches);
                    double then = soon[j] + inches * ((1 - FAST_ANYWAY) / Math.min(v, can) + FAST_ANYWAY / v) + close;
                    if (then >= next[k]) continue;
                    next[k] = then;
                    before[i][k] = (byte) j;
                }
            }
            double[] swap = soon;
            soon = next;
            next = swap;
        }

        seconds = soon[goal];
        double[] at = new double[stages + 1];
        for (int i = stages, k = goal; i >= 0; i--) {
            at[i] = faces[i][k];
            k = before[i][k];
        }
        double[] headings = new double[points];
        for (int p = 0, i = 1; p < points; p++) {
            while (i < stages && p > ends[i]) i++;
            double a = s[ends[i - 1]], share = Math.max(0, Math.min(1, (s[p] - a) / Math.max(1e-6, s[ends[i]] - a)));
            headings[p] = at[i - 1] + (at[i] - at[i - 1]) * share;
        }
        return headings;
    }

    /** By how many inches the robot is too close to something between two points, if it turns evenly from one heading to the other. */
    private static double between(double[] x, double[] y, double[] s, int from, int to, double before, double after, Room room) {
        double lacks = 0;
        for (int i = 1; i < PIECES; i++) {
            int p = from + (to - from) * i / PIECES;
            double face = before + (after - before) * (s[p] - s[from]) / Math.max(1e-6, s[to] - s[from]);
            lacks = Math.max(lacks, room.lacks(s[p], x[p], y[p], Math.cos(face), Math.sin(face)));
        }
        return lacks;
    }

    /**
     * The fastest the robot can go.
     *
     * @param top no faster than this
     * @param way where to, as the robot sees it: 0 is ahead
     * @param bends how much its way bends per inch, and {@code turns} how much the robot turns per inch
     */
    private double speed(double top, double way, double bends, double turns) {
        double c = Math.cos(way), s = Math.sin(way), turning = m.kVw * Math.abs(turns);
        double ahead = m.kVx * c, bendsAhead = -m.kAx * bends * s, aside = m.kVy * s, bendsAside = m.kAy * bends * c;
        double v = top;
        for (int i = 0; i < 2; i++) {
            // Volts for driving ahead, to the side and for turning. The wheels can share them so that the two largest have to fit.
            double x = (ahead + bendsAhead * v) * v, y = (aside + bendsAside * v) * v, w = turning * v;
            double moreX = Math.signum(x) * (ahead + 2 * bendsAhead * v), moreY = Math.signum(y) * (aside + 2 * bendsAside * v);
            x = Math.abs(x) + m.kSx * Math.min(1, Math.abs(ahead * v) / STICKS);
            y = Math.abs(y) + m.kSy * Math.min(1, Math.abs(aside * v) / STICKS);
            boolean turnsLeast = w < x && w < y;
            double all = turnsLeast ? x + y : Math.max(x, y) + w;
            double more = turnsLeast ? moreX + moreY : (x > y ? moreX : moreY) + turning;
            if (i == 0 && all <= volts) return v;
            v = Math.max(5, Math.min(top, v - (all - volts) / Math.max(0.02, more)));
        }
        return v;
    }

    /** In which direction the place is that comes so many inches after a point, in radians. After its end, the way goes straight on. */
    private static double wayTo(double[] x, double[] y, double[] s, int p, double inches) {
        int end = x.length - 1, q = p;
        while (q < end && s[q] < s[p] + inches) q++;
        double beyond = Math.max(0, s[p] + inches - s[end]), on = way(x, y, end);
        return Math.atan2(y[q] + beyond * Math.sin(on) - y[p], x[q] + beyond * Math.cos(on) - x[p]);
    }

    /** Which way it goes at a point, in radians. */
    static double way(double[] x, double[] y, int p) {
        int a = Math.max(0, p - 1), b = Math.min(x.length - 1, p + 1);
        return Math.atan2(y[b] - y[a], x[b] - x[a]);
    }

    /** How much it bends at a point, in radians per inch: above 0 to the left. */
    static double bend(double[] x, double[] y, int p) {
        p = Math.max(1, Math.min(x.length - 2, p));
        double ax = x[p] - x[p - 1], ay = y[p] - y[p - 1], bx = x[p + 1] - x[p], by = y[p + 1] - y[p];
        double inches = (Math.sqrt(ax * ax + ay * ay) + Math.sqrt(bx * bx + by * by)) / 2;
        return inches < 1e-9 ? 0 : Math.atan2(ax * by - ay * bx, ax * bx + ay * by) / inches;
    }
}
