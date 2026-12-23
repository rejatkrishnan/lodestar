package io.github.rejatkrishnan.lodestar.localization;

import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;

/**
 * Takes a wrong gyro calibration out of the heading.
 *
 * <p>A gyro first has to learn what standing still looks like. If somebody touches the robot in that quarter of a
 * second, the heading creeps from then on. A Pinpoint even hides it: while the robot stands perfectly still, so does
 * its heading, and it only creeps once the robot moves or shakes. {@link ReadyCheck} calibrates it again before START.
 *
 * <p>This is for what still goes wrong. The odometry wheels are witnesses: a robot cannot turn without rolling them.
 * When the heading creeps although they stand still, the gyro counts that much too much, and from then on it is taken
 * off.
 */
public final class SteadyGyro implements Odometry {
    static final double DEGREE = Math.PI / 180;

    /** The odometry wheels stand still as long as they roll less than this, in inches. */
    private static final double STILL = 0.005;

    /** They have to stand still for this long first. The heading is then looked at in parts this long, in seconds. */
    private static final double SETTLE = 0.15, PART = 0.25;

    /** No gyro creeps faster than this, so then the robot really turns. */
    private static final double FASTEST = 2 * DEGREE;

    /** How much a gyro may creep in a second: when it calibrated undisturbed, when nobody knows, and at the very best. */
    private static final double SURE = 0.03 * DEGREE, UNSURE = 0.5 * DEGREE, BEST = 0.008 * DEGREE;

    private final SafeOdometry sensor;
    private final Clock clock;
    private final boolean on;
    private double forwardLeft, strafeForward;

    private Pose sensed; // what the sensor says
    private Pose pose; // the same movements with a gyro that does not creep
    private double readAt, turn;

    /** What the gyro counts too much, in radians per second, and how far off that may be. */
    private double error, doubt = UNSURE;

    // Since the wheels stopped. A gyro that hides its error only shows it while the heading changes.
    private double forwardAt, strafeAt, still;
    private double partTime, partTurn, time, turned, squares;
    private int parts;
    private double errorBefore, doubtBefore;

    /** @param pods where the odometry wheels are */
    public SteadyGyro(SafeOdometry sensor, PodCalibration pods, Clock clock) {
        this.sensor = sensor;
        this.clock = clock;
        on = sensor.canCalibrateGyro();
        locate(pods);
    }

    private void locate(PodCalibration pods) {
        forwardLeft = pods.forwardLeft;
        strafeForward = pods.strafeForward;
        sensed = pose = sensor.pose();
        readAt = clock.seconds();
        forget();
    }

    private void forget() {
        error = 0;
        doubt = UNSURE;
        startWatching();
    }

    @Override
    public void update() {
        sensor.update();
        if (sensor.readFailed()) return;
        double now = clock.seconds(), dt = now - readAt;
        readAt = now;
        Pose next = sensor.pose();
        turn = next.heading - sensed.heading;
        if (error == 0 && pose == sensed) {
            sensed = pose = next;
        } else {
            // A turn that is not real also moves the position, because the wheels are not in the middle of the robot.
            double extra = turn == 0 ? 0 : error * dt;
            double middle = sensed.heading + turn / 2, c = Math.cos(middle), s = Math.sin(middle);
            double dx = next.x - sensed.x, dy = next.y - sensed.y;
            sensed = next;
            move(dx * c + dy * s - forwardLeft * extra, dy * c - dx * s + strafeForward * extra, turn - extra);
        }
        if (!on) return;
        if (sensor.restarted()) forget();
        watch(dt);
    }

    private void move(double ahead, double left, double turn) {
        double middle = pose.heading + turn / 2, c = Math.cos(middle), s = Math.sin(middle);
        pose = new Pose(pose.x + ahead * c - left * s, pose.y + ahead * s + left * c, pose.heading + turn);
    }

    /** Starts to look at the heading once the wheels stand still from here on. */
    void startWatching() {
        still = partTime = partTurn = time = turned = squares = 0;
        parts = 0;
        errorBefore = error;
        doubtBefore = doubt;
        if (!on) return;
        RawPods raw = sensor.raw();
        forwardAt = raw.forward;
        strafeAt = raw.strafe;
    }

    private void watch(double dt) {
        RawPods raw = sensor.raw();
        if (Math.abs(raw.forward - forwardAt) > STILL || Math.abs(raw.strafe - strafeAt) > STILL) {
            startWatching();
            return;
        }
        still += dt;
        if (still < SETTLE || turn == 0) return;
        partTime += dt;
        partTurn += turn;
        if (partTime < PART) return;
        double rate = partTurn / partTime;
        if (Math.abs(rate) > FASTEST) {
            startWatching();
            return;
        }
        time += partTime;
        turned += partTurn;
        squares += rate * rate;
        partTime = partTurn = 0;
        if (++parts >= 3) learn();
    }

    /** Works out again what the gyro counts too much, now that more of the time without turning has been seen. */
    private void learn() {
        // The wheels do not notice a very small turn, and a robot that shakes gives a different answer every time.
        double seen = turned / time;
        double hidden = 0.5 * STILL / Math.max(0.5, Math.hypot(forwardLeft, strafeForward)) / time;
        double spread = Math.max(0, squares / parts - seen * seen) / (parts - 1);
        double unsure = hidden * hidden + spread + BEST * BEST, before = doubtBefore * doubtBefore;
        double surprise = seen - errorBefore;
        // So far off that something must have disturbed the calibration after all.
        if (surprise * surprise > 9 * (unsure + before)) before = UNSURE * UNSURE;
        double weight = 1 / unsure, weightBefore = 1 / before;
        double better = (errorBefore * weightBefore + seen * weight) / (weightBefore + weight);
        // It has crept like that since the wheels stopped.
        double crept = (better - error) * time;
        move(-forwardLeft * crept, strafeForward * crept, -crept);
        error = better;
        doubt = Math.max(BEST, 1 / Math.sqrt(weightBefore + weight));
    }

    /** What the gyro was found to count too much, in degrees per second. The heading no longer has it in it. */
    public double errorDegrees() {
        return error / DEGREE;
    }

    @Override
    public boolean canCalibrateGyro() {
        return on;
    }

    @Override
    public void calibrateGyro() {
        sensor.calibrateGyro();
        forget();
    }

    @Override
    public boolean isCalibrating() {
        return sensor.isCalibrating();
    }

    /** Nobody touched the robot while the gyro calibrated. */
    void trustCalibration() {
        doubt = SURE;
        startWatching();
    }

    @Override
    public boolean readFailed() {
        return sensor.readFailed();
    }

    @Override
    public String problem() {
        return sensor.problem();
    }

    @Override
    public Pose pose() {
        return pose;
    }

    @Override
    public Twist velocity() {
        Twist v = sensor.velocity();
        if (error == 0 || turn == 0) return v;
        return new Twist(v.vx - forwardLeft * error, v.vy + strafeForward * error, v.omega - error);
    }

    @Override
    public RawPods raw() {
        return sensor.raw();
    }

    @Override
    public void calibrate(PodCalibration calibration) {
        sensor.calibrate(calibration);
        locate(calibration);
    }
}
