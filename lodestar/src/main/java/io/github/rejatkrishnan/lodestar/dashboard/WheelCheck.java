package io.github.rejatkrishnan.lodestar.dashboard;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * Finds out how hard each drive wheel pushes, compared with the others. A robot that steers by its odometry drives almost
 * as well as before when one of its motors is not plugged in. So nobody notices, until another robot pushes it away.
 *
 * <p>In every quarter of a second the robot gets faster or slower: ahead, to the left, and in turning. Each wheel adds
 * something to all three, as long as its motor gets more voltage than it makes by itself at that speed. The four numbers
 * that explain the whole run best are how hard the wheels push.
 */
final class WheelCheck {
    /** Which way each wheel moves the robot: ahead, to the left, and around to the left. In the order of the table. */
    private static final int[][] SIGNS = {{1, 1, 1, 1}, {-1, 1, 1, -1}, {-1, 1, -1, 1}};

    /** Seconds over which it looks at a change in speed. Noise and rocking hide what happens in less. */
    private static final double SPAN = 0.25;

    /** Seconds. A loop that takes longer waits for a hub that does not answer. Nobody knows when the motors were told something in it. */
    private static final double WAITS = 0.08;

    /** So many moments are enough to be sure, and more than that take longer without helping. */
    private static final int FEWEST = 150, MOST = 1500;

    /** The fit has to explain most of what the robot did. Otherwise something else moved it. */
    private static final double UNEXPLAINED = 0.45;

    /** How strongly it believes that all wheels are alike before it has seen anything. */
    private static final double DOUBT = 0.03;

    /** Seconds until the motors do what they are told, and top speeds in in/s. It takes those that fit best. */
    private static final double[] DELAYS = {0.01, 0.02, 0.03}, TOP_SPEEDS = {65, 80, 100, 125};

    /** Inches from the middle of the robot to where the wheels push it around. It does not have to be exact. */
    private static final double ARM = 13;

    /** A wheel is weak if it surely pushes less than so much of what the other three do. */
    private static final double WEAK = 0.75;

    /** A robot pushes something along for so many seconds or less before it gets past it, or its way ends there. */
    private static final double HELD = 1.5;

    /** In a long run, so many looks at what is left without a part of it are enough. */
    private static final int LOOKS = 40;

    /** How hard the wheels pushed. */
    static final class Strengths {
        /** Of each wheel, where 1 is the average of the four. */
        final double[] of = {1, 1, 1, 1};

        /** How far off each of these numbers is as a rule. After a short drive that can be a lot. */
        final double[] unsure = new double[4];

        /** When something held the robot back the most, in seconds, if these numbers leave that out. Otherwise NaN. */
        double heldAt = Double.NaN;

        private final double[][] does = new double[3][]; // what a push, its gears and its rollers do along each axis
        private WheelCheck check;
        private List<Moment> moments;

        int weakest() {
            int weakest = 0;
            for (int k = 1; k < 4; k++) if (of[k] < of[weakest]) weakest = k;
            return weakest;
        }

        /** How hard a wheel pushed compared with the other three, where 1 is as hard as they did. */
        double share(int wheel) {
            return of[wheel] / ((4 - of[wheel]) / 3);
        }

        /** True if it was weaker than the others, and not by chance. */
        boolean isWeak(int wheel) {
            return share(wheel) + 3 * unsure[wheel] < WEAK;
        }

        /**
         * When a corner of the robot pushes something along for a second, the wheel there seems to be weak. But without that second, it is as strong
         * as the others. Returns how hard all of them pushed the rest of the time, or null if this wheel is weak then, too.
         */
        Strengths withoutWhatHeld(int wheel) {
            double first = check.time[check.from], length = check.time[check.to] - first, step = Math.max(HELD / 3, length / LOOKS);
            double least = 1, began = 0;
            Strengths best = null;
            for (double out = first - HELD + step; out < first + length; out += step) {
                List<Moment> rest = new ArrayList<>();
                for (Moment m : moments) if (m.to <= out || m.from >= out + HELD) rest.add(m);
                if (rest.size() == moments.size() || rest.size() < FEWEST / 2) continue;
                Strengths without = new Strengths();
                double unexplained = check.fit(rest, without);
                if (unexplained >= least || without.share(wheel) + without.unsure[wheel] < WEAK) continue;
                least = unexplained;
                began = out;
                best = without;
            }
            if (best == null) return null;
            double most = 0;
            for (Moment m : moments) {
                double off = m.to <= began || m.from >= began + HELD ? 0 : best.off(m);
                if (off <= most) continue;
                most = off;
                best.heldAt = (m.from + m.to) / 2;
            }
            return best;
        }

        /** How much of what happened then they don't explain. */
        private double off(Moment m) {
            double sum = 0;
            for (int axis = 0; axis < 3; axis++) {
                double off = m.change[axis] - does[axis][1] * m.gears[axis] - does[axis][2] * m.rollers[axis];
                for (int k = 0; k < 4; k++) off -= does[axis][0] * SIGNS[axis][k] * of[k] * m.push[k];
                sum += off * off;
            }
            return sum;
        }
    }

    /** One moment: how the speeds changed, the push of each wheel, and the friction in the gears and under the wheels. */
    private static final class Moment {
        final double[] change = new double[3], push = new double[4], gears = new double[3], rollers = new double[3];
        double from, to, counts; // seconds: when it was, and how long it is until the next one
    }

    private final float[] time, volts, answered;
    private final boolean[] free;
    private final float[][] power = new float[4][];
    private final double[][] speed, gained; // ahead, left, turning; and how much of that something pushed it to
    private final double[][] wheel, rubbed; // of each wheel: its speed, and its friction, added up
    private final double[][] rolled; // the friction of the rollers of the front wheels and of the back wheels, added up
    private final int from, to;

    private WheelCheck(RunTable table, int from, int to, boolean[] free) {
        this.from = from;
        this.to = to;
        this.free = free;
        time = table.column("seconds");
        volts = table.column("volts");
        answered = table.column("odometryRead", 1);
        float[] ahead = table.column("forwardSpeed", 0), left = table.column("leftSpeed", 0);
        float[] turn = table.column("turnSpeed", 0);
        int n = table.rows;
        speed = new double[3][n];
        gained = new double[3][n];
        wheel = new double[4][n];
        rubbed = new double[4][n];
        rolled = new double[2][n];
        for (int k = 0; k < 4; k++) power[k] = table.column(RunReport.WHEELS[k], 0);
        for (int i = 0; i < n; i++) {
            speed[0][i] = ahead[i];
            speed[1][i] = left[i];
            speed[2][i] = ARM * Math.toRadians(turn[i]);
            for (int k = 0; k < 4; k++) {
                for (int axis = 0; axis < 3; axis++) wheel[k][i] += SIGNS[axis][k] * speed[axis][i];
                if (i > 0) rubbed[k][i] = rubbed[k][i - 1] + direction(wheel[k][i]) * (time[i] - time[i - 1]);
            }
            if (i == 0) continue;
            // Rollers only turn when their wheel moves to the side. In a turn, the front wheels move one way and the back ones the other.
            rolled[0][i] = rolled[0][i - 1] + direction(speed[1][i] + speed[2][i] / 2) * (time[i] - time[i - 1]);
            rolled[1][i] = rolled[1][i - 1] + direction(speed[1][i] - speed[2][i] / 2) * (time[i] - time[i - 1]);
            // A robot that turns while it drives ahead moves more and more to its side. Nothing has to push it there.
            double turned = Math.toRadians(turn[i]) * (time[i] - time[i - 1]);
            gained[0][i] = gained[0][i - 1] + speed[0][i] - speed[0][i - 1] - turned * speed[1][i];
            gained[1][i] = gained[1][i - 1] + speed[1][i] - speed[1][i - 1] + turned * speed[0][i];
            gained[2][i] = gained[2][i - 1] + speed[2][i] - speed[2][i - 1];
        }
    }

    /**
     * How hard each wheel pushed. Null if the robot did not drive enough to say, or if something else moved it.
     *
     * @param free the rows in which nothing but its wheels moved it, as far as that is known
     */
    static Strengths strengths(RunTable table, int from, int to, boolean[] free) {
        WheelCheck check = new WheelCheck(table, from, to, free);
        Strengths best = null;
        double least = UNEXPLAINED;
        for (double delay : DELAYS) {
            for (double top : TOP_SPEEDS) {
                List<Moment> all = check.moments(delay, top);
                if (all.size() < FEWEST) return null;
                Strengths strengths = new Strengths();
                double unexplained = check.fit(all, strengths);
                if (unexplained >= least) continue;
                least = unexplained;
                best = strengths;
                best.check = check;
                best.moments = all;
            }
        }
        return best;
    }

    private static double direction(double speed) {
        return Math.max(-1, Math.min(1, speed / 3));
    }

    private List<Moment> moments(double delay, double top) {
        int n = time.length;
        double[][] pushed = new double[4][n]; // added up
        for (int i = 1, sent = 0; i < n; i++) {
            while (sent < i - 1 && time[sent + 1] <= time[i] - delay) sent++;
            for (int k = 0; k < 4; k++) {
                double p = power[k][sent], own = 12.5 * wheel[k][i] / top, push = p * volts[i] - own;
                if (p * wheel[k][i] > 0 && push * wheel[k][i] < 0) push = 0; // REV hubs let a motor coast then
                pushed[k][i] = pushed[k][i - 1] + push * (time[i] - time[i - 1]);
            }
        }
        List<Moment> all = new ArrayList<>();
        int step = 1 + (to - from) / MOST;
        for (int a = from; a <= to; a += step) {
            int b = Arrays.binarySearch(time, a, to + 1, (float) (time[a] + SPAN));
            if (b < 0) b = -b - 1;
            if (b > to) break;
            double span = time[b] - time[a], works = 0;
            for (int k = 0; k < 4; k++) works += Math.abs(power[k][a]);
            boolean stands = Math.hypot(speed[0][a], speed[1][a]) + Math.abs(speed[2][a]) < 4;
            if (span > 1.8 * SPAN || works < 0.2 || stands) continue;
            boolean known = true;
            for (int i = a; i <= b && known; i++) known = answered[i] == 1 && free[i] && (i == a || time[i] - time[i - 1] < WAITS);
            if (!known) continue;
            Moment m = new Moment();
            for (int k = 0; k < 4; k++) m.push[k] = (pushed[k][b] - pushed[k][a]) / span;
            for (int axis = 0; axis < 3; axis++) {
                m.change[axis] = (gained[axis][b] - gained[axis][a]) / span;
                for (int k = 0; k < 4; k++) m.gears[axis] += SIGNS[axis][k] * (rubbed[k][b] - rubbed[k][a]) / span;
            }
            m.rollers[1] = (rolled[0][b] - rolled[0][a] + rolled[1][b] - rolled[1][a]) / span;
            m.rollers[2] = (rolled[0][b] - rolled[0][a] - rolled[1][b] + rolled[1][a]) / span;
            m.from = time[a];
            m.to = time[b];
            m.counts = time[Math.min(to, a + step)] - time[a];
            all.add(m);
        }
        return all;
    }

    /**
     * Finds the strengths that explain the moments best. How much a push does along each axis is not known either. So it
     * takes turns: the one with the other as it is, and then the other way round.
     *
     * @return the share of what happened that they do not explain
     */
    private double fit(List<Moment> all, Strengths strengths) {
        double[][] does = strengths.does;
        double left = 0, happened = 0, seconds = 0;
        for (Moment m : all) seconds += m.counts;
        for (int round = 0; round < 8; round++) {
            left = happened = 0;
            for (int axis = 0; axis < 3; axis++) {
                double[][] squares = new double[3][3];
                double[] sums = new double[3];
                double[] each = new double[3];
                double total = 0;
                for (Moment m : all) {
                    each[0] = 0;
                    for (int k = 0; k < 4; k++) each[0] += SIGNS[axis][k] * strengths.of[k] * m.push[k];
                    each[1] = m.gears[axis];
                    each[2] = m.rollers[axis];
                    count(squares, sums, each, m.change[axis]);
                    total += m.change[axis] * m.change[axis];
                }
                double[] found = does[axis] = solve(squares, sums);
                happened += total;
                left += total - found[0] * sums[0] - found[1] * sums[1] - found[2] * sums[2];
            }
            double[][] squares = new double[4][4];
            double[] sums = new double[4], each = new double[4];
            for (Moment m : all) {
                for (int axis = 0; axis < 3; axis++) {
                    for (int k = 0; k < 4; k++) each[k] = does[axis][0] * SIGNS[axis][k] * m.push[k];
                    double rubs = does[axis][1] * m.gears[axis] + does[axis][2] * m.rollers[axis];
                    count(squares, sums, each, m.change[axis] - rubs);
                }
            }
            // What a run does not show, such as one side against the other when it never turned, counts as equal.
            double doubt = DOUBT * (squares[0][0] + squares[1][1] + squares[2][2] + squares[3][3]) / 4;
            for (int k = 0; k < 4; k++) {
                squares[k][k] += doubt;
                sums[k] += doubt;
            }
            double[] found = solve(squares, sums);
            double average = (found[0] + found[1] + found[2] + found[3]) / 4;
            if (!(average > 0)) return 1;
            for (int k = 0; k < 4; k++) {
                strengths.of[k] = found[k] / average;
                // Moments that lie closer together than their span say nearly the same.
                double[] one = new double[4];
                one[k] = 1;
                strengths.unsure[k] = Math.sqrt(solve(squares, one)[k] * left / 3 * SPAN / seconds);
            }
        }
        return left / Math.max(1e-9, happened);
    }

    private static void count(double[][] squares, double[] sums, double[] each, double result) {
        for (int i = 0; i < each.length; i++) {
            sums[i] += each[i] * result;
            for (int k = 0; k < each.length; k++) squares[i][k] += each[i] * each[k];
        }
    }

    /** Solves the normal equations of a least squares fit. */
    private static double[] solve(double[][] squares, double[] sums) {
        int n = sums.length;
        double[] x = sums.clone();
        double[][] m = new double[n][];
        for (int i = 0; i < n; i++) {
            m[i] = squares[i].clone();
            m[i][i] = m[i][i] * (1 + 1e-6) + 1e-9; // what never happened gives 0
        }
        for (int i = 0; i < n; i++) {
            for (int r = i + 1; r < n; r++) {
                double f = m[r][i] / m[i][i];
                for (int c = i; c < n; c++) m[r][c] -= f * m[i][c];
                x[r] -= f * x[i];
            }
        }
        for (int i = n - 1; i >= 0; i--) {
            for (int c = i + 1; c < n; c++) x[i] -= m[i][c] * x[c];
            x[i] /= m[i][i];
        }
        return x;
    }
}
