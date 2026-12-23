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
    /** How often most robots rock per second, and how quickly that dies out (1 is at once). */
    static final double USUAL = 11, SETTLES = 0.2;

    /** How much the speed changes by itself in a second. Squares of in/s, like the numbers below. */
    private static final double DRIVING = 8;

    /** Further off than this many times the usual is no noise: something hit the robot. */
    private static final double HIT = 4.5;

    /** Speed of the whole robot, and the acceleration that the motors do not explain. */
    double speed, push;

    /** How far the bottom of the robot has swung out from under it, and how fast it swings. */
    double rock, rockSpeed;

    /** How often the robot rocks per second. */
    double rocks = USUAL;

    /** How surprising the last reading was: how far off the filter was, compared with how far off it is as a rule. */
    double off, usual;

    /** True if it was so surprising that something must have hit the robot. */
    boolean hit;

    private final double scale; // squared
    private final double pushing, rocking, rough;
    private final double[][] p = new double[4][4], next = new double[4][4]; // how unsure each of the four is
    private final double[][] f = new double[4][4];
    private final double[] gain = new double[4];

    /** @param scale how large numbers are in this direction, compared with inches */
    AxisFilter(double scale) {
        this(scale, 160000);
    }

    /** @param pushing how much a push changes by itself in a second */
    AxisFilter(double scale, double pushing) {
        this(scale, pushing, 7200, 1.44);
    }

    /**
     * @param pushing how much a push changes by itself in a second
     * @param rocking how much the rocking does
     * @param rough how rough a measurement is
     */
    AxisFilter(double scale, double pushing, double rocking, double rough) {
        this.scale = scale * scale;
        this.pushing = pushing;
        this.rocking = rocking;
        this.rough = rough;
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
        moveOn(dt);
        speed += (accel + push) * dt;
        double swung = f[2][2] * rockSpeed + f[2][3] * rock;
        rock = f[3][2] * rockSpeed + f[3][3] * rock;
        rockSpeed = swung;

        // Share what the sensors say between the four.
        off = measured - speed - rockSpeed;
        hit = off * off > HIT * HIT * usual;
        if (hit) {
            p[0][0] += off * off;
            usual += off * off;
        }
        settle();
        speed += gain[0] * off;
        push += gain[1] * off;
        rockSpeed += gain[2] * off;
        rock += gain[3] * off;
    }

    /** How much less sure it is of the four after some more time. */
    private void moveOn(double dt) {
        double w = 2 * Math.PI * rocks, fade = SETTLES * w, swing = w * Math.sqrt(1 - SETTLES * SETTLES);
        double e = Math.exp(-fade * dt), c = Math.cos(swing * dt), s = Math.sin(swing * dt) / swing;
        f[0][1] = dt;
        f[2][2] = e * (c - fade * s);
        f[2][3] = -e * w * w * s;
        f[3][2] = e * s;
        f[3][3] = e * (c + fade * s);
        multiply(f, p, next, false);
        multiply(next, f, p, true);
        p[0][0] += DRIVING * scale * dt;
        p[1][1] += pushing * scale * dt;
        p[2][2] += rocking * scale * dt;
        usual = p[0][0] + 2 * p[0][2] + p[2][2] + rough * scale;
    }

    /** What a reading counts for with each of the four, and how sure it is after that. */
    private void settle() {
        for (int i = 0; i < 4; i++) gain[i] = (p[i][0] + p[i][2]) / usual;
        for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) next[i][j] = p[i][j] - gain[i] * (p[0][j] + p[2][j]);
        for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) p[i][j] = (next[i][j] + next[j][i]) / 2;
    }

    /**
     * Gets ready to follow many robots that only differ in how they are pushed. All that this takes much work for is the same for
     * them. Then call {@link #follow(double[], double, double, double)} for each.
     */
    void prepare(double dt) {
        moveOn(dt);
        settle();
    }

    /**
     * Follows one of many robots, see {@link #prepare}.
     *
     * @param robot its speed, push, rockSpeed and rock, which this changes
     * @return how far off it was
     */
    double follow(double[] robot, double measured, double accel, double dt) {
        double speed = robot[0] + (accel + robot[1]) * dt;
        double rockSpeed = f[2][2] * robot[2] + f[2][3] * robot[3], rock = f[3][2] * robot[2] + f[3][3] * robot[3];
        double off = measured - speed - rockSpeed;
        robot[0] = speed + gain[0] * off;
        robot[1] += gain[1] * off;
        robot[2] = rockSpeed + gain[2] * off;
        robot[3] = rock + gain[3] * off;
        return off;
    }

    /**
     * Keeps track of what this filter would say if there had been another push all the time, 1 time as large or 5 times. It is
     * enough to know that for 1, because all of it grows evenly. Call it after {@link #update}.
     *
     * @param trace a column of four numbers for each such push: what it would have added to speed, push, rockSpeed and rock
     * @param k which column
     * @param accel the push now
     * @return how much of the last surprise it would explain
     */
    double trace(double[][] trace, int k, double accel, double dt) {
        double speed = trace[0][k] + (trace[1][k] + accel) * dt, push = trace[1][k];
        double swings = f[2][2] * trace[2][k] + f[2][3] * trace[3][k], swung = f[3][2] * trace[2][k] + f[3][3] * trace[3][k];
        double seen = speed + swings;
        trace[0][k] = speed - gain[0] * seen;
        trace[1][k] = push - gain[1] * seen;
        trace[2][k] = swings - gain[2] * seen;
        trace[3][k] = swung - gain[3] * seen;
        return seen;
    }

    /** There really was such a push, so many times as large. */
    void follow(double[][] trace, int k, double times) {
        speed += times * trace[0][k];
        push += times * trace[1][k];
        rockSpeed += times * trace[2][k];
        rock += times * trace[3][k];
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
