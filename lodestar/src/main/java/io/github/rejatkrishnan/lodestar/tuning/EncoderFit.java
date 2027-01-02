package io.github.rejatkrishnan.lodestar.tuning;

import io.github.rejatkrishnan.lodestar.localization.DriveWheels;

/**
 * Finds out how the encoders of the drive motors count, on a robot with odometry wheels. Those say how far it went, so nobody needs a
 * tape measure. If they fail one day, the drive wheels can stand in for them.
 *
 * <p>What an encoder counts is so many ticks for each inch ahead, so many for each inch to the left, and so many for each radian. Drives
 * in all directions tell these three numbers for each wheel.
 */
final class EncoderFit {
    /** Which way each wheel rolls when the robot slides to the left, and when it turns to the left. */
    private static final double[] LEFT = {-1, 1, 1, -1}, TURN = {-1, 1, -1, 1};

    /** The four wheels are alike. When one of these numbers is off by more than this share, something else is plugged in there. */
    private static final double ALIKE = 0.2;

    /** The drives have to say as much as so many inches ahead and to the left, and so many radians. */
    private static final double ENOUGH = 40, ENOUGH_TURNS = 4;

    private final boolean plain;
    private final double[][] sums = new double[3][3], counted = new double[4][3];

    /**
     * Takes in one drive.
     *
     * @param ticks what each encoder counted meanwhile
     */
    void add(double ahead, double left, double turned, double[] ticks) {
        double[] went = {ahead, plain ? 0 : left, turned};
        for (int i = 0; i < 3; i++) {
            for (int k = 0; k < 3; k++) sums[i][k] += went[i] * went[k];
            for (int wheel = 0; wheel < 4; wheel++) counted[wheel][i] += went[i] * ticks[wheel];
        }
    }

    /** @param plain the robot has plain wheels, which never slide to the side */
    EncoderFit(boolean plain) {
        this.plain = plain;
        if (plain) sums[1][1] = 1; // all the others in that row and column stay 0, so it does not matter to them
    }

    /** What the drives have shown, or null if these are not the encoders of four wheels that are alike. */
    DriveWheels result() {
        double least = ENOUGH * ENOUGH / 4;
        if (sums[0][0] < least || !plain && sums[1][1] < least || sums[2][2] < ENOUGH_TURNS * ENOUGH_TURNS / 4) return null;
        double[][] each = new double[4][];
        double[] all = new double[3];
        boolean[] reversed = new boolean[4];
        for (int wheel = 0; wheel < 4; wheel++) {
            double[] its = each[wheel] = solve(sums, counted[wheel]);
            reversed[wheel] = its[0] < 0;
            double way = reversed[wheel] ? -1 : 1;
            its[0] *= way;
            its[1] *= way * LEFT[wheel];
            its[2] *= way * TURN[wheel];
            for (int i = 0; i < 3; i++) all[i] += its[i] / 4;
        }
        for (double[] its : each) {
            for (int i = 0; i < 3; i += plain ? 2 : 1) if (!(Math.abs(its[i] - all[i]) < ALIKE * all[i])) return null;
        }
        return new DriveWheels(reversed, 1 / all[0], plain ? 0 : 1 / all[1], all[2]);
    }

    /** Solves three equations with three unknowns. */
    private static double[] solve(double[][] m, double[] r) {
        double[] x = new double[3];
        double all = determinant(m);
        for (int i = 0; i < 3; i++) {
            double[][] with = {m[0].clone(), m[1].clone(), m[2].clone()};
            for (int k = 0; k < 3; k++) with[k][i] = r[k];
            x[i] = determinant(with) / all;
        }
        return x;
    }

    private static double determinant(double[][] m) {
        return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    }
}
