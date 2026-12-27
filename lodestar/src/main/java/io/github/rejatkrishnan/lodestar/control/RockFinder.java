package io.github.rejatkrishnan.lodestar.control;

import java.util.Arrays;

/**
 * Finds out how often a robot rocks on its wheels, by listening to it while it drives.
 *
 * <p>A light robot rocks quicker than a tall and heavy one, and a robot with its lift up slower than with the lift
 * down. So this follows the robot with one filter for each rate, and sees which of them foretells the readings best.
 * It does that separately for driving forward and for sliding sideways.
 */
final class RockFinder {
    /**
     * Rocks per second. The first filter believes that the robot does not rock at all. There are none above the usual
     * rate, because a filter for that rate also works well for robots that rock twice as quickly.
     */
    private static final double[] RATES = {0, 4.5, 5.6, 7, 8.8, AxisFilter.USUAL};

    /** How sure it has to be: that the robot rocks, and that another rate fits better than the one in use. */
    private static final double SURE = 12, BETTER = 6;

    /** Seconds of driving that it remembers, and how many readings it takes before it says anything. */
    private static final double MEMORY = 10, ENOUGH = 60;

    /** It is enough to compare the filters after every so many readings. */
    private static final int LOOKS = 10;

    /** One for each rate. How unsure they are is the same for both directions. */
    private final AxisFilter[] filters = new AxisFilter[RATES.length];

    /** For each direction and rate: speed, push, rockSpeed and rock, as in {@link AxisFilter}. */
    private final double[][][] robots = new double[2][RATES.length][4];

    /** For each filter, the squares of how far off it was against what it expected, and the logarithms of what it expected. */
    private final double[][] squares = new double[2][RATES.length];
    private final double[] logs = new double[RATES.length], fits = new double[RATES.length];

    private final int[] chosen = {RATES.length - 1, RATES.length - 1};
    private double heard; // readings
    private int unseen; // since it last compared the filters

    RockFinder() {
        for (int k = 0; k < RATES.length; k++) {
            filters[k] = new AxisFilter(1, 400, 8, 5000, k == 0 ? 0 : 50, 1);
            if (k > 0) filters[k].rocks = RATES[k];
        }
    }

    void reset(double vx, double vy) {
        for (int k = 0; k < RATES.length; k++) {
            filters[k].reset(0);
            for (double[][] axis : robots) Arrays.fill(axis[k], 0);
            robots[0][k][0] = vx;
            robots[1][k][0] = vy;
        }
    }

    /**
     * Takes in a reading.
     *
     * @param accel what the motors do to the robot, forward and to the left
     * @param c cosine and
     * @param s sine of how far the robot turned the other way since the last reading
     * @param blurs how far off this reading may be in each direction, because nobody knows exactly when it was taken
     */
    void listen(double vx, double vy, double[] accel, double c, double s, double dt, double[] blurs) {
        boolean moves = vx * vx + vy * vy > 4;
        double keep = 1 - dt / MEMORY, blur = Math.max(Math.abs(blurs[0]), Math.abs(blurs[1]));
        if (moves) heard = heard * keep + 1;
        for (int k = 0; k < RATES.length; k++) {
            AxisFilter f = filters[k];
            double[] x = robots[0][k], y = robots[1][k];
            double forward = x[0] * c - y[0] * s;
            y[0] = x[0] * s + y[0] * c;
            x[0] = forward;
            f.blur = blur;
            f.moveOn(dt);
            double offX = f.foretell(x, vx, accel[0], dt), offY = f.foretell(y, vy, accel[1], dt);
            double squareX = offX * offX, squareY = offY * offY;
            f.settle(Math.max(squareX, squareY));
            f.correct(x, offX);
            f.correct(y, offY);
            if (!moves) continue;
            squares[0][k] = squares[0][k] * keep + Math.min(40, squareX / f.usual);
            squares[1][k] = squares[1][k] * keep + Math.min(40, squareY / f.usual);
            logs[k] = logs[k] * keep + Math.log(f.usual);
        }
        if (!moves || heard < ENOUGH || ++unseen < LOOKS) return;
        unseen = 0;
        choose(0);
        choose(1);
    }

    private void choose(int axis) {
        int best = 1;
        for (int k = 0; k < RATES.length; k++) {
            // How well a filter fits: the logarithm of how likely it makes the readings, however rough they are in general.
            fits[k] = -(heard * Math.log(Math.max(1e-9, squares[axis][k] / heard)) + logs[k]) / 2;
            if (k > 1 && fits[k] > fits[best]) best = k;
        }
        if (fits[best] > fits[0] + SURE && fits[best] > fits[chosen[axis]] + BETTER) chosen[axis] = best;
    }

    /** How often the robot rocks per second when it drives forward (0) or sideways (1). */
    double rate(int axis) {
        return RATES[chosen[axis]];
    }
}
