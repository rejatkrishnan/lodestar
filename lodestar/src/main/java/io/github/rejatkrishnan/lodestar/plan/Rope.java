package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Angles;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * A rope from one place to another, pulled tight around some round posts. That is the shortest way past them. Between two posts it is a
 * straight line that touches both of them, and at a post it lies against its edge.
 */
final class Rope {
    /** No tight rope turns around a post by more than this, in radians. */
    static final double TOO_FAR = 1.5 * Math.PI;

    int size;

    /** The posts in their order. The first and the last one are the ends of the rope. */
    double[] x = new double[8], y = new double[8];

    /**
     * How far the rope stays away from the middle of each post: above 0 if it goes around the post to the left, below 0 to the right, and
     * 0 if it only bends there.
     */
    double[] round = new double[8];

    /** How much of that is a thing that stands there, such as a FLOWER. */
    double[] thick = new double[8];

    double length;
    boolean curved; // it leaves or reaches a narrow place in a curve
    int first, last; // for plain wheels: where the robot has room to turn for the first time, and for the last time, or 0
    boolean moves; // with plain wheels: it begins where the robot already rolls
    int rolledOut; // at this one of its points, that robot could stop, or 0

    private double[] fromX, fromY, toX, toY, way, line, turn; // each line, and how far the rope turns at the post before it

    void add(double px, double py, double around, double thickness) {
        if (size == x.length) {
            x = Arrays.copyOf(x, 2 * size);
            y = Arrays.copyOf(y, 2 * size);
            round = Arrays.copyOf(round, 2 * size);
            thick = Arrays.copyOf(thick, 2 * size);
        }
        x[size] = px;
        y[size] = py;
        round[size] = around;
        thick[size++] = thickness;
    }

    Rope copy() {
        return part(0, size - 1);
    }

    /** The rope from one of its posts to another. If it goes around one of these, both parts end in the middle of that. */
    Rope part(int from, int to) {
        Rope part = new Rope();
        for (int i = from; i <= to; i++) part.add(x[i], y[i], i == from || i == to ? 0 : round[i], thick[i]);
        return part;
    }

    /** A rope that first comes from another place, and bends where this one begins. */
    Rope after(double px, double py) {
        return after(Collections.singletonList(new double[] {px, py}));
    }

    /** A rope that first goes along these points, and bends where this one begins. */
    Rope after(List<double[]> points) {
        Rope longer = new Rope();
        int more = points.size();
        for (double[] p : points) longer.add(p[0], p[1], 0, 0);
        for (int i = 0; i < size; i++) longer.add(x[i], y[i], round[i], thick[i]);
        longer.rolledOut = more;
        longer.curved = curved;
        longer.first = first == 0 ? 0 : first + more;
        longer.last = last == 0 ? 0 : last + more;
        longer.pull();
        return longer;
    }

    /** Which way the rope goes at its start, in radians. */
    double firstWay() {
        return way[0];
    }

    /** How far the rope turns at a place where it only bends, in radians. */
    double bends(int i) {
        return Math.abs(Angles.wrap(way[i] - way[i - 1]));
    }

    /** Pulls the rope tight. Call this after the last change. */
    void pull() {
        int n = size - 1;
        fromX = new double[n];
        fromY = new double[n];
        toX = new double[n];
        toY = new double[n];
        way = new double[n];
        line = new double[n];
        turn = new double[n];
        length = 0;
        for (int i = 0; i < n; i++) {
            way[i] = tangent(x[i], y[i], round[i], x[i + 1], y[i + 1], round[i + 1]);
            double leftX = -Math.sin(way[i]), leftY = Math.cos(way[i]);
            fromX[i] = x[i] - round[i] * leftX;
            fromY[i] = y[i] - round[i] * leftY;
            toX[i] = x[i + 1] - round[i + 1] * leftX;
            toY[i] = y[i + 1] - round[i + 1] * leftY;
            line[i] = Math.hypot(toX[i] - fromX[i], toY[i] - fromY[i]);
            // After a post became thicker or thinner, the rope may not touch it any more. Then it seems to turn almost all the way around.
            double turns = i == 0 ? 0 : turned(way[i - 1], way[i], round[i]);
            turn[i] = turns > TOO_FAR ? 0 : Math.signum(round[i]) * turns;
            length += Math.abs(turn[i] * round[i]) + line[i];
        }
    }

    /**
     * Which way the straight line goes that touches two posts, in radians. The rope goes around each of them to the left if its number is
     * above 0. If one post lies inside the other, there is no such line, and this is only close to one.
     */
    static double tangent(double ax, double ay, double aRound, double bx, double by, double bRound) {
        double dx = bx - ax, dy = by - ay, far = Math.sqrt(dx * dx + dy * dy);
        return Math.atan2(dy, dx) - (aRound == bRound ? 0 : Math.asin(Math.max(-1, Math.min(1, (bRound - aRound) / far))));
    }

    /** How far a rope turns around a post between two lines, in radians: to the left if {@code round} is above 0, otherwise to the right. */
    static double turned(double before, double after, double round) {
        double turn = Math.signum(round) * (after - before);
        turn -= 2 * Math.PI * Math.floor(turn / (2 * Math.PI));
        return turn > 2 * Math.PI - 1e-6 ? 0 : turn;
    }

    /** Where the rope is at evenly spaced distances from its start to its end. */
    void points(double[] px, double[] py) {
        int last = px.length - 1, i = 0;
        double begins = 0, bent = 0; // where line i begins, together with the bend before it, and how long that bend is
        for (int k = 0; k <= last; k++) {
            double at = length * k / last;
            while (i + 1 < line.length && at > begins + bent + line[i]) {
                begins += bent + line[i++];
                bent = Math.abs(turn[i] * round[i]);
            }
            double on = at - begins;
            if (on < bent) {
                double a = way[i - 1] + turn[i] * on / bent; // which way it goes here
                px[k] = x[i] + round[i] * Math.sin(a);
                py[k] = y[i] - round[i] * Math.cos(a);
            } else {
                double share = line[i] < 1e-9 ? 0 : Math.min(1, (on - bent) / line[i]);
                px[k] = fromX[i] + (toX[i] - fromX[i]) * share;
                py[k] = fromY[i] + (toY[i] - fromY[i]) * share;
            }
        }
    }
}
