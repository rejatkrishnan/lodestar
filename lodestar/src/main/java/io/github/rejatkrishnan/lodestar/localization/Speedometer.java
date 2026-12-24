package io.github.rejatkrishnan.lodestar.localization;

import io.github.rejatkrishnan.lodestar.geometry.Twist;

/**
 * Tells how fast the robot is from how far it has moved.
 *
 * <p>A hub says how far a wheel has rolled, but not exactly when. Being half a thousandth of a second off hardly matters from one
 * reading to the next if a loop takes 15 thousandths, but it matters a lot if it takes 4. So a robot with quick loops looks back
 * further than to its last reading.
 */
final class Speedometer {
    /** How many seconds it looks back. */
    private static final double SPAN = 0.012;

    /** How many readings it keeps. */
    private static final int KEPT = 16;

    private final double[] times = new double[KEPT], aheads = new double[KEPT], lefts = new double[KEPT], turns = new double[KEPT];
    private int count;
    private double ahead, left, turn; // how far the robot has moved so far

    /** Begins at this moment. What the robot did before says nothing about its speed. */
    void start(double time) {
        count = 0;
        note(time);
    }

    /**
     * @param ahead how far the robot has moved since the last call, in the directions as the robot sees them
     * @return how fast it is
     */
    Twist moved(double time, double ahead, double left, double turn) {
        this.ahead += ahead;
        this.left += left;
        this.turn += turn;
        note(time);
        double from = Math.max(time - SPAN, times[Math.max(0, count - KEPT) % KEPT]);
        int after = count - 1;
        while (times[(after - 1) % KEPT] > from) after--;
        // Most of the time that moment was between two readings.
        int a = (after - 1) % KEPT, b = after % KEPT;
        double part = (from - times[a]) / (times[b] - times[a]), seconds = time - from;
        return new Twist((this.ahead - between(aheads, a, b, part)) / seconds, (this.left - between(lefts, a, b, part)) / seconds,
                (this.turn - between(turns, a, b, part)) / seconds);
    }

    private static double between(double[] all, int a, int b, double part) {
        return all[a] + part * (all[b] - all[a]);
    }

    private void note(double time) {
        int slot = count++ % KEPT;
        times[slot] = time;
        aheads[slot] = ahead;
        lefts[slot] = left;
        turns[slot] = turn;
    }
}
