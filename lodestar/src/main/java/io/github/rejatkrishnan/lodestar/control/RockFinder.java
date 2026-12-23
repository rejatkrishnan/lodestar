package io.github.rejatkrishnan.lodestar.control;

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

    private final AxisFilter[][] filters = new AxisFilter[2][RATES.length];

    /** For each filter, the squares of how far off it was against what it expected, and the logarithms of those. */
    private final double[][] squares = new double[2][RATES.length], logs = new double[2][RATES.length];

    private final int[] chosen = {RATES.length - 1, RATES.length - 1};
    private double heard; // readings

    RockFinder() {
        for (AxisFilter[] axis : filters) {
            for (int k = 0; k < RATES.length; k++) {
                axis[k] = new AxisFilter(1, 5000, k == 0 ? 0 : 50, 1);
                if (k > 0) axis[k].rocks = RATES[k];
            }
        }
    }

    void reset(double vx, double vy) {
        for (AxisFilter f : filters[0]) f.reset(vx);
        for (AxisFilter f : filters[1]) f.reset(vy);
    }

    /**
     * Takes in a reading.
     *
     * @param accel what the motors do to the robot, forward and to the left
     * @param c cosine and
     * @param s sine of how far the robot turned the other way since the last reading
     */
    void listen(double vx, double vy, double[] accel, double c, double s, double dt) {
        boolean moves = Math.hypot(vx, vy) > 2;
        double keep = Math.exp(-dt / MEMORY);
        if (moves) heard = heard * keep + 1;
        for (int k = 0; k < RATES.length; k++) {
            AxisFilter x = filters[0][k], y = filters[1][k];
            double forward = x.speed * c - y.speed * s;
            y.speed = x.speed * s + y.speed * c;
            x.speed = forward;
            x.update(vx, accel[0], dt);
            y.update(vy, accel[1], dt);
            if (!moves) continue;
            for (int axis = 0; axis < 2; axis++) {
                AxisFilter f = filters[axis][k];
                squares[axis][k] = squares[axis][k] * keep + Math.min(40, f.off * f.off / f.usual);
                logs[axis][k] = logs[axis][k] * keep + Math.log(f.usual);
            }
        }
        if (!moves || heard < ENOUGH) return;
        choose(0);
        choose(1);
    }

    private void choose(int axis) {
        int best = 1;
        for (int k = 2; k < RATES.length; k++) if (fit(axis, k) > fit(axis, best)) best = k;
        double fit = fit(axis, best);
        if (fit > fit(axis, 0) + SURE && fit > fit(axis, chosen[axis]) + BETTER) chosen[axis] = best;
    }

    /** How well a filter fits: the logarithm of how likely it makes the readings, however rough they are in general. */
    private double fit(int axis, int k) {
        return -(heard * Math.log(Math.max(1e-9, squares[axis][k] / heard)) + logs[axis][k]) / 2;
    }

    /** How often the robot rocks per second when it drives forward (0) or sideways (1). */
    double rate(int axis) {
        return RATES[chosen[axis]];
    }
}
