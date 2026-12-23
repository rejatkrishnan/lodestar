package io.github.rejatkrishnan.lodestar.control;

import java.util.Arrays;

/**
 * Splits the speed measured in one direction into how fast the whole robot moves and how fast it rocks on its
 * wheels.
 *
 * <p>A robot that is pushed leans, and swings back and forth about ten times a second until that dies out. The
 * odometry wheels are at the floor, so they feel every swing. Whoever corrects a swing as if the robot were
 * driving wrong comes half a swing too late, and keeps the robot shaking.
 *
 * <p>This is a Kalman filter. It knows how the motors push the robot, that some steady push may come on top of
 * that, and how quickly robots rock. What swings that quickly is rocking, and everything else is driving.
 */
final class AxisFilter {
    /** How often robots rock per second, and how quickly that dies out (1 is at once). */
    private static final double ROCKS = 11, SETTLES = 0.2;

    /** How much each part changes by itself in a second, and how rough a measurement is. Squares of in/s. */
    private static final double DRIVING = 8, PUSHING = 160000, ROCKING = 7200, ROUGH = 1.44;

    /** Further off than this many times the usual is no noise: something hit the robot. */
    private static final double HIT = 4.5;

    /** Speed of the whole robot, and the acceleration that the motors do not explain. */
    double speed, push;

    /** How far the bottom of the robot has swung out from under it, and how fast it swings. */
    double rock, rockSpeed;

    private final double scale; // squared
    private final double[][] p = new double[4][4], next = new double[4][4]; // how unsure each of the four is
    private final double[][] f = new double[4][4];
    private final double[] gain = new double[4];

    /** @param scale how large numbers are in this direction, compared with inches */
    AxisFilter(double scale) {
        this.scale = scale * scale;
        f[0][0] = f[1][1] = 1;
        reset(0);
    }

    void reset(double measured) {
        speed = measured;
        push = rock = rockSpeed = 0;
        for (double[] row : p) Arrays.fill(row, 0);
        p[0][0] = 9 * scale;
        p[1][1] = 400 * scale;
        p[2][2] = scale;
    }

    /**
     * @param measured the speed that the sensors give
     * @param accel what the motors do to the robot, as far as known
     * @param dt seconds since the last call
     */
    void update(double measured, double accel, double dt) {
        // Drive on, and swing on.
        double w = 2 * Math.PI * ROCKS, fade = SETTLES * w, swing = w * Math.sqrt(1 - SETTLES * SETTLES);
        double e = Math.exp(-fade * dt), c = Math.cos(swing * dt), s = Math.sin(swing * dt) / swing;
        f[0][1] = dt;
        f[2][2] = e * (c - fade * s);
        f[2][3] = -e * w * w * s;
        f[3][2] = e * s;
        f[3][3] = e * (c + fade * s);
        speed += (accel + push) * dt;
        double swung = f[2][2] * rockSpeed + f[2][3] * rock;
        rock = f[3][2] * rockSpeed + f[3][3] * rock;
        rockSpeed = swung;
        multiply(f, p, next, false);
        multiply(next, f, p, true);
        p[0][0] += DRIVING * scale * dt;
        p[1][1] += PUSHING * scale * dt;
        p[2][2] += ROCKING * scale * dt;

        // Share what the sensors say between the four.
        double off = measured - speed - rockSpeed;
        double usual = p[0][0] + 2 * p[0][2] + p[2][2] + ROUGH * scale;
        if (off * off > HIT * HIT * usual) {
            p[0][0] += off * off;
            usual += off * off;
        }
        for (int i = 0; i < 4; i++) gain[i] = (p[i][0] + p[i][2]) / usual;
        speed += gain[0] * off;
        push += gain[1] * off;
        rockSpeed += gain[2] * off;
        rock += gain[3] * off;
        for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) next[i][j] = p[i][j] - gain[i] * (p[0][j] + p[2][j]);
        for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) p[i][j] = (next[i][j] + next[j][i]) / 2;
    }

    /** out = a b, or a b' when flipped. */
    private static void multiply(double[][] a, double[][] b, double[][] out, boolean flipped) {
        for (int i = 0; i < 4; i++) {
            for (int j = 0; j < 4; j++) {
                double sum = 0;
                for (int k = 0; k < 4; k++) sum += a[i][k] * (flipped ? b[j][k] : b[k][j]);
                out[i][j] = sum;
            }
        }
    }
}
