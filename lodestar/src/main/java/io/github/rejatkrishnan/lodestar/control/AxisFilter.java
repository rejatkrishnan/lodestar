package io.github.rejatkrishnan.lodestar.control;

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

    /** Further off than this many times the usual is no noise: something hit the robot. */
    private static final double HIT = 4.5;

    /** A reading is hardly ever further off than this many times its {@link #blur}. */
    private static final double SHARP = 3;

    /** Speed of the whole robot, and the acceleration that the motors do not explain. */
    double speed, push;

    /** How far the bottom of the robot has swung out from under it, and how fast it swings. */
    double rock, rockSpeed;

    /** How often the robot rocks per second. */
    double rocks = USUAL;

    /** How far off the next reading may be, besides what every reading is, because nobody knows exactly when it was taken. */
    double blur;

    /** How surprising the last reading was: how far off the filter was, compared with how far off it is as a rule. */
    double off, usual;

    /** True if it was so surprising that something must have hit the robot. */
    boolean hit;

    /**
     * So much off is a hit, too, if the reading itself is sharp enough to tell. {@link #usual} is larger than that, because robots rock.
     * But no robot rocks that much from one reading to the next.
     */
    double atOnce = Double.POSITIVE_INFINITY;

    private final double scale; // squared
    private final double starts, driving, pushing, rocking, rough;

    // How unsure it is of each of the four, and how much two of them are wrong together. 0 is the speed, 1 the push, 2 how fast the
    // robot swings and 3 how far. This runs for many filters on every loop, so there are no tables and no loops here.
    private double p00, p01, p02, p03, p11, p12, p13, p22, p23, p33;

    // What becomes of the swing in one step: how fast it is comes from how fast and how far it was, and how far does, too.
    private double fastFromFast, fastFromFar, farFromFast, farFromFar;

    /** How much of a surprise each of the four takes over. */
    private double gain0, gain1, gain2, gain3;

    /** One that says how the robot drives forward or sideways. */
    static AxisFilter forDriving() {
        return new AxisFilter(1, 400, 100, 20000, 7200, 1.44);
    }

    /** One that says how the robot turns. Gyros are a lot more exact than odometry wheels, and robots hardly rock that way. */
    static AxisFilter forTurning() {
        return new AxisFilter(0.1, 400, 120, 6000, 54, 0.11);
    }

    /**
     * One that says how plain wheels slide to the side. Nothing pushes them that way, and they hardly slide. So most of what the sensors
     * say about that is noise, and a robot that answered it with its steering would twitch.
     */
    static AxisFilter forSliding() {
        return new AxisFilter(1, 0, 10, 0, 1, 1.44);
    }

    /**
     * The other numbers are squares of in/s, with this scale.
     *
     * @param scale how large numbers are in this direction, compared with inches
     * @param starts how hard something may push the robot from the beginning
     * @param driving how much the speed changes by itself in a second
     * @param pushing how much a push does
     * @param rocking how much the rocking does
     * @param rough how rough a measurement is
     */
    AxisFilter(double scale, double starts, double driving, double pushing, double rocking, double rough) {
        this.scale = scale * scale;
        this.starts = starts;
        this.driving = driving;
        this.pushing = pushing;
        this.rocking = rocking;
        this.rough = rough;
        reset(0);
    }

    void reset(double measured) {
        speed = measured;
        push = rock = rockSpeed = 0;
        startAgain();
    }

    /** Knows nothing yet about how the robot moves. */
    void startAgain() {
        p01 = p02 = p03 = p12 = p13 = p23 = p33 = 0;
        p00 = 9 * scale;
        p11 = starts * scale;
        p22 = scale;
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
        double swings = fastFromFast * rockSpeed + fastFromFar * rock;
        rock = farFromFast * rockSpeed + farFromFar * rock;
        rockSpeed = swings;

        // Share what the sensors say between the four.
        off = measured - speed - rockSpeed;
        settle(off * off);
        speed += gain0 * off;
        push += gain1 * off;
        rockSpeed += gain2 * off;
        rock += gain3 * off;
    }

    /** What looked like rocking in some direction was the robot itself. {@code left} is the filter for the other axis. */
    void noRocking(double ux, double uy, AxisFilter left) {
        double fast = rockSpeed * ux + left.rockSpeed * uy, far = rock * ux + left.rock * uy;
        speed += fast * ux;
        left.speed += fast * uy;
        rockSpeed -= fast * ux;
        left.rockSpeed -= fast * uy;
        rock -= far * ux;
        left.rock -= far * uy;
    }

    /** How much less sure it is of the four after some more time. Then comes {@link #settle}. */
    void moveOn(double dt) {
        double w = 2 * Math.PI * rocks, fade = SETTLES * w, swing = w * Math.sqrt(1 - SETTLES * SETTLES);
        double e = Math.exp(-fade * dt), c = Math.cos(swing * dt), s = Math.sin(swing * dt) / swing;
        double a = fastFromFast = e * (c - fade * s), b = fastFromFar = -e * w * w * s;
        double g = farFromFast = e * s, h = farFromFar = e * (c + fade * s);
        double p11 = this.p11, p12 = this.p12, p13 = this.p13, p22 = this.p22, p23 = this.p23, p33 = this.p33;
        double p02 = this.p02 + dt * p12, p03 = this.p03 + dt * p13;
        p00 += dt * (2 * p01 + dt * p11) + driving * scale * dt;
        p01 += dt * p11;
        this.p11 = p11 + pushing * scale * dt;
        this.p02 = a * p02 + b * p03;
        this.p03 = g * p02 + h * p03;
        this.p12 = a * p12 + b * p13;
        this.p13 = g * p12 + h * p13;
        this.p22 = a * a * p22 + 2 * a * b * p23 + b * b * p33 + rocking * scale * dt;
        this.p23 = a * g * p22 + (a * h + b * g) * p23 + b * h * p33;
        this.p33 = g * g * p22 + 2 * g * h * p23 + h * h * p33;
        usual = p00 + 2 * this.p02 + this.p22 + rough * scale + blur * blur;
    }

    /**
     * What a reading counts for with each of the four, and how sure it is of them after that.
     *
     * @param squared how far off the filter was, squared. If that is far more than usual, only the reading counts.
     */
    void settle(double squared) {
        hit = squared > HIT * HIT * usual || squared > atOnce * atOnce + SHARP * SHARP * blur * blur;
        if (hit) {
            p00 += squared;
            usual += squared;
        }
        double h0 = p00 + p02, h1 = p01 + p12, h2 = p02 + p22, h3 = p03 + p23;
        double g0 = gain0 = h0 / usual, g1 = gain1 = h1 / usual, g2 = gain2 = h2 / usual, g3 = gain3 = h3 / usual;
        p00 -= g0 * h0;
        p01 -= g0 * h1;
        p02 -= g0 * h2;
        p03 -= g0 * h3;
        p11 -= g1 * h1;
        p12 -= g1 * h2;
        p13 -= g1 * h3;
        p22 -= g2 * h2;
        p23 -= g2 * h3;
        p33 -= g3 * h3;
    }

    /**
     * Lets one of many robots drive on. They only differ in how they are pushed and in what the sensors say. All that takes much work
     * is the same for them, so {@link #moveOn} and {@link #settle} are called once for all, before and after this.
     *
     * @param robot its speed, push, rockSpeed and rock, which this changes
     * @return how far off it was
     */
    double foretell(double[] robot, double measured, double accel, double dt) {
        double fast = robot[2], far = robot[3], speed = robot[0] + (accel + robot[1]) * dt;
        double swings = fastFromFast * fast + fastFromFar * far;
        robot[0] = speed;
        robot[2] = swings;
        robot[3] = farFromFast * fast + farFromFar * far;
        return measured - speed - swings;
    }

    /** Puts one of those robots right, after it was so far off. */
    void correct(double[] robot, double off) {
        robot[0] += gain0 * off;
        robot[1] += gain1 * off;
        robot[2] += gain2 * off;
        robot[3] += gain3 * off;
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
        double push = trace[1][k], fast = trace[2][k], far = trace[3][k], speed = trace[0][k] + (push + accel) * dt;
        double swings = fastFromFast * fast + fastFromFar * far, seen = speed + swings;
        trace[0][k] = speed - gain0 * seen;
        trace[1][k] = push - gain1 * seen;
        trace[2][k] = swings - gain2 * seen;
        trace[3][k] = farFromFast * fast + farFromFar * far - gain3 * seen;
        return seen;
    }

    /** There really was such a push, so many times as large. */
    void follow(double[][] trace, int k, double times) {
        speed += times * trace[0][k];
        push += times * trace[1][k];
        rockSpeed += times * trace[2][k];
        rock += times * trace[3][k];
    }
}
