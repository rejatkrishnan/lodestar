package io.github.rejatkrishnan.lodestar.dashboard;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * The balls that a robot has launched. Nothing on it sees them, but each one takes some speed from the launcher's wheel at once, and then the motor
 * brings that back. So the log of the wheel's speed says when each ball came, and how fast the wheel turned then.
 */
final class RunLaunches {
    static final class Ball {
        /** The last row before the wheel lost its speed, and the one in which it had that back, or the last one that counts for this ball. */
        final int row, to;

        /** In RPM: how fast the wheel turned just before, how fast it should have turned, and how much of its speed it lost. */
        final double rpm, goal, lost;

        /** So many seconds after the ball, the wheel was at its speed again. NaN if something came in between, such as the next ball. */
        final double back;

        Ball(int row, int to, double rpm, double goal, double lost, double back) {
            this.row = row;
            this.to = to;
            this.rpm = rpm;
            this.goal = goal;
            this.lost = lost;
            this.back = back;
        }
    }

    /** A ball takes the speed from the wheel within so many seconds. Nothing else is that quick. */
    private static final double AT_ONCE = 0.05;

    /**
     * It takes at least this share of the speed, and so many times as much as what the numbers of this wheel lose now and then although it launches
     * nothing: less than that in this share of all rows.
     */
    private static final double LEAST = 0.015, NOISE = 2.5, CALM = 0.8;

    /** So many seconds after its motor has braked the wheel, that still shows. */
    private static final double BRAKED = 0.03;

    /** A wheel that loses more than this share of its speed at once has no readings, or something has blocked it. */
    private static final double MOST = 0.6;

    /** No ball flies far from a wheel that should turn slower than so many RPM. */
    private static final double SLOWEST = 1000;

    /** Before a wheel gets its first ball, it is this close to its speed, and nobody is just changing that by more than this. */
    private static final double CLOSE = 0.15, STEADY = 0.04;

    /** The log of a wheel that doesn't say when it was ready: then it was so once it was this close. */
    private static final double READY = 0.03;

    /** For so many seconds after a hub had no power, its wheel is still getting back to its speed. */
    private static final double HUB_IS_BACK = 1;

    /** The next ball may come before the wheel is as close again. But this close it has to be. */
    private static final double CLOSER = 0.3;

    /** The wheel has its speed back once only this share of it is missing. */
    private static final double BACK = 0.01;

    /** Some wheels are always a little too slow. Such a wheel has its speed back when it is as fast as before, if that was this close to its goal. */
    private static final double NEARLY = 0.95;

    /** The speed before a ball is the average between so many seconds before it. Right before, the ball already touches the wheel. */
    private static final double FROM = 0.12, UNTIL = 0.03;

    /** A wheel that doesn't get its speed back within so many seconds is too slow for another reason than this ball. */
    private static final double COMES_BACK = 1.5;

    /** Once it has this share of the lost speed back, it can feel the next ball. */
    private static final double FEELS = 0.4;

    /** For so many seconds after a ball, a light wheel may swing around its speed. Then another ball has to take so many times as much. */
    private static final double SWINGS = 0.25, MORE = 2;

    /** Balls from one place come one soon after the other: within so many seconds, and so many inches from each other. */
    private static final double SET = 4, SAME_PLACE = 6;

    private final float[] time, x, y;
    private final int start, last;
    private final List<int[]> outages;

    /** The wheel that felt the most balls. Null if the robot has launched nothing. */
    final RunTable.Part wheel;

    /** All of its balls, in sets that came from one place. */
    final List<List<Ball>> sets = new ArrayList<>();

    /** @param outages from which to which row a hub did not work */
    RunLaunches(RunTable table, int start, int last, List<int[]> outages) {
        this.start = start;
        this.last = last;
        this.outages = outages;
        time = table.column("seconds");
        x = table.column("x");
        y = table.column("y");
        RunTable.Part with = null;
        List<Ball> balls = new ArrayList<>();
        for (RunTable.Part p : table.parts) {
            if (!p.kind.equals("wheel") || p.value == null || p.goal == null || p.power == null) continue;
            List<Ball> its = find(p);
            if (its.size() <= balls.size()) continue;
            balls = its;
            with = p;
        }
        wheel = with;
        Ball before = null;
        for (Ball each : balls) {
            boolean same = before != null && time[each.row] - time[before.row] < SET
                    && Math.hypot(x[each.row] - x[before.row], y[each.row] - y[before.row]) < SAME_PLACE;
            if (!same) sets.add(new ArrayList<>());
            sets.get(sets.size() - 1).add(each);
            before = each;
        }
    }

    private List<Ball> find(RunTable.Part p) {
        List<Ball> found = new ArrayList<>();
        double least = NOISE * usualFall(p);
        int free = start, before = -1; // the last ball is over before this row, and it has taken its speed in that one
        int ready = -1; // since this row, or -1. On the way to its speed, a wheel may turn too fast for a moment, and then too slow
        for (int i = start + 1; i <= last; i++) {
            double goal = p.goal[i];
            if (!(goal >= SLOWEST) || isOut(i)) {
                free = i;
                before = ready = -1;
                continue;
            }
            if (!isSteady(p, i)) ready = -1;
            else if (ready < 0 && (p.ready == null ? Math.abs(p.value[i] - goal) < READY * goal : p.ready[i] == 1)) ready = i;
            int from = highest(p, free, i);
            if (ready < 0 || from < ready) continue;
            double lost = fall(p, from, i), needed = Math.max(least, LEAST * goal) * (before >= 0 && time[i] - time[before] < SWINGS ? MORE : 1);
            // A motor that is slowing its wheel down on purpose brakes, or it pushes less than before.
            boolean isPushed = (p.power[i] > p.power[from] + 0.01 || p.power[i] > 0.95) && !hasBraked(p, from, i);
            double close = before >= 0 && time[i] - time[before] < COMES_BACK ? CLOSER : CLOSE;
            boolean wasFast = Math.abs(p.value[from] - p.goal[from]) < close * goal;
            if (!(lost >= needed) || lost > MOST * goal || !isPushed || !wasFast || p.value[i] > goal - 0.5 * needed) continue;
            Ball ball = ball(p, free, from, i);
            if (ball.lost - Math.max(0, ball.rpm - ball.goal) < needed) continue; // it was only too fast for a moment
            found.add(ball);
            before = i;
            free = i = Math.max(i, feelsAgain(p, lowest(p, from, i), ball));
        }
        return found;
    }

    private boolean hasBraked(RunTable.Part p, int from, int row) {
        for (int i = row - 1; i >= start && time[from] - time[i] < BRAKED; i--) if (p.power[i] <= 0) return true;
        return false;
    }

    private boolean isOut(int row) {
        for (int[] each : outages) if (row >= each[0] && time[row] < time[each[1]] + HUB_IS_BACK) return true;
        return false;
    }

    /** By how much the numbers of the wheel fall now and then, although it launches nothing. */
    private double usualFall(RunTable.Part p) {
        double[] all = new double[last - start + 1];
        int n = 0;
        for (int i = start + 1; i <= last; i++) {
            if (!(p.goal[i] >= SLOWEST) || !(Math.abs(p.value[i] - p.goal[i]) < CLOSE * p.goal[i]) || !isSteady(p, i)) continue;
            all[n++] = Math.max(0, fall(p, highest(p, start, i), i));
        }
        Arrays.sort(all, 0, n);
        return n == 0 ? 0 : all[(int) (CALM * n)];
    }

    /** Nobody has changed by much how fast the wheel has to turn. Launchers that get to their speed bit by bit change that all the time. */
    private boolean isSteady(RunTable.Part p, int row) {
        int i = row;
        while (i > start && time[row] - time[i - 1] <= FROM) i--;
        return Math.abs(p.goal[row] - p.goal[i]) < STEADY * p.goal[row];
    }

    /** How much speed the wheel lost from one row to another. If its goal has fallen, too, that part doesn't count. */
    private static double fall(RunTable.Part p, int from, int to) {
        double fell = p.value[from] - p.value[to];
        return Math.min(fell, fell - (p.goal[from] - p.goal[to]));
    }

    /** The latest of the rows right before this one in which the wheel was the fastest. A robot with slow loops has only one of them. */
    private int highest(RunTable.Part p, int free, int row) {
        int best = row - 1;
        for (int i = row - 2; i >= free && time[row] - time[i] <= AT_ONCE; i--) if (p.value[i] > p.value[best]) best = i;
        return best;
    }

    /** The row in which the wheel was the slowest, as long as it only gets slower. */
    private int lowest(RunTable.Part p, int from, int row) {
        int low = row;
        while (low < last && time[low + 1] - time[from] < 3 * AT_ONCE && p.value[low + 1] <= p.value[low] && p.goal[low + 1] > 0) low++;
        return low;
    }

    /** @param from the last row before the wheel got slower, and {@code row} the first one in which it has lost enough */
    private Ball ball(RunTable.Part p, int free, int from, int row) {
        double sum = 0, goals = 0;
        int n = 0;
        for (int i = from; i >= free && time[row] - time[i] <= FROM; i--) {
            if (time[row] - time[i] < UNTIL) continue;
            sum += p.value[i];
            goals += p.goal[i];
            n++;
        }
        double rpm = n == 0 ? p.value[from] : sum / n, goal = n == 0 ? p.goal[from] : goals / n;
        int low = lowest(p, from, row), to = low;
        double share = (1 - BACK) * Math.min(1, Math.max(NEARLY, rpm / goal));
        boolean isBack = false, next = false;
        while (to < last && !isBack && !next && p.goal[to + 1] > 0 && time[to + 1] - time[row] < COMES_BACK) {
            to++;
            isBack = p.value[to] > share * p.goal[to];
            int top = highest(p, low, to);
            next = fall(p, top, to) > LEAST * p.goal[to] && p.power[to] >= p.power[top];
        }
        return new Ball(from, to, rpm, goal, rpm - p.value[low], isBack ? time[to] - time[row] : Double.NaN);
    }

    /** The first row in which the wheel can feel another ball. */
    private int feelsAgain(RunTable.Part p, int low, Ball ball) {
        int i = low;
        while (i < ball.to && p.value[i] < p.value[low] + FEELS * ball.lost) i++;
        return i;
    }

    /** All balls one after the other. */
    List<Ball> balls() {
        List<Ball> all = new ArrayList<>();
        for (List<Ball> set : sets) all.addAll(set);
        return all;
    }
}
