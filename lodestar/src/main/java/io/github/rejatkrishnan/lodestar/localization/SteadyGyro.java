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
 * When the heading creeps although they stand still, the gyro counts that much too much. From then on it is taken off. It
 * was like that on the way there too, so once the robot drives on, its position and its heading are put right.
 */
public final class SteadyGyro implements Odometry {
    static final double DEGREE = Math.PI / 180;

    /** The odometry wheels stand still as long as they roll less than this, in inches. */
    private static final double STILL = 0.005;

    /** They have to stand still for this long first. The heading is then looked at in parts this long, in seconds. */
    private static final double SETTLE = 0.15, PART = 0.125;

    /** So many parts show how quickly the heading creeps. A few are enough if it creeps so quickly that there is no doubt. */
    private static final int ENOUGH = 6, FEW = 3;

    /** So many times as much as the heading may be off by chance leaves no doubt. */
    private static final double CLEARLY = 4;

    /** How far off the heading in the middle of a part is at least. */
    private static final double ROUGH = 0.01 * DEGREE;

    /** No gyro creeps faster than this, so then the robot really turns. */
    private static final double FASTEST = 2 * DEGREE;

    /**
     * How much a gyro may creep in a second: when it calibrated undisturbed, when nobody knows, and at the very best. The
     * one in the hub keeps calibrating by itself.
     */
    private static final double SURE = 0.03 * DEGREE, UNSURE = 0.5 * DEGREE, BEST = 0.008 * DEGREE, HUB = 0.05 * DEGREE;

    /** How long ago a gyro may have crept as it does now, in seconds. What it did before that, nobody can tell. */
    private static final double LONG_AGO = 10;

    private final SafeOdometry sensor;
    private final Clock clock;
    private final boolean on, isPinpoint;
    private double forwardLeft, strafeForward;

    private Pose sensed; // what the sensor says
    private Pose pose; // the same movements with a gyro that does not creep
    private double readAt, turn;
    private double forwardWas, strafeWas; // at the last reading
    private boolean resting;

    /** What the gyro counts too much, in radians per second, and how far off that may be. */
    private double error, doubt;

    /** False until the gyro has shown for the first time since it calibrated how quickly it creeps. */
    private boolean checked;

    /** True once it has shown it at this stop. */
    private boolean seen;

    // How far one more radian per second would have turned and moved the robot since somebody last knew where it was, and
    // how much of that turn was at this stop.
    private double away, awayX, awayY, awayAtRest;

    // Since the wheels stopped. A Pinpoint hides its error, and only shows it while the heading changes.
    private double forwardAt, strafeAt, still;
    private double time, turned; // so far
    private double partTime, partTurn, partTimes, partTurns; // in the latest part, and their sums to find its middle
    private double parts, sumT, sumA, sumTT, sumTA, sumAA; // for the line through the middles of all parts
    private double errorBefore, doubtBefore;

    /** @param pods where the odometry wheels are */
    public SteadyGyro(SafeOdometry sensor, PodCalibration pods, Clock clock) {
        this.sensor = sensor;
        this.clock = clock;
        on = sensor.needsSteadyGyro();
        isPinpoint = sensor.canCalibrateGyro();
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
        startAgain(isPinpoint ? UNSURE : HUB);
    }

    private void startAgain(double newDoubt) {
        doubt = newDoubt;
        seen = false;
        startWatching();
        placed();
        checked = false;
    }

    @Override
    public void placed() {
        away = awayX = awayY = awayAtRest = 0;
    }

    /** True if the heading comes from a gyro alone. Three odometry wheels know it by themselves. */
    boolean watchesGyro() {
        return on;
    }

    /** True unless the gyro hides what it gets wrong right now. */
    private boolean creeps() {
        return turn != 0 || !isPinpoint;
    }

    @Override
    public void update() {
        sensor.update();
        if (sensor.readFailed()) return;
        double now = clock.seconds(), dt = now - readAt;
        readAt = now;
        Pose next = sensor.pose(), before = pose;
        turn = next.heading - sensed.heading;
        boolean stands = on && !rolled() && resting;
        if (error == 0 && pose == sensed && !stands) {
            sensed = pose = next;
        } else {
            // A turn that is not real also moves the position, because the wheels are not in the middle of the robot.
            double extra = stands ? turn : creeps() ? error * dt : 0;
            double middle = sensed.heading + turn / 2, c = Math.cos(middle), s = Math.sin(middle);
            double dx = next.x - sensed.x, dy = next.y - sensed.y;
            sensed = next;
            move(dx * c + dy * s - forwardLeft * extra, dy * c - dx * s + strafeForward * extra, turn - extra);
        }
        if (!on) return;
        if (sensor.restarted()) forget();
        else if (!resting) addUp(before, creeps() ? dt : 0);
        watch(dt);
    }

    /** Remembers what this step would have been if the gyro had crept a little more. */
    private void addUp(Pose before, double dt) {
        double middle = (before.heading + pose.heading) / 2, c = Math.cos(middle), s = Math.sin(middle);
        double turnedBy = away + dt / 2;
        awayX += turnedBy * (pose.y - before.y) - (forwardLeft * c + strafeForward * s) * dt;
        awayY -= turnedBy * (pose.x - before.x) + (forwardLeft * s - strafeForward * c) * dt;
        away += dt;
    }

    /** True if an odometry wheel has rolled since the last reading. */
    private boolean rolled() {
        RawPods raw = sensor.raw();
        boolean same = raw.forward == forwardWas && raw.strafe == strafeWas;
        forwardWas = raw.forward;
        strafeWas = raw.strafe;
        return !same;
    }

    private void move(double ahead, double left, double turn) {
        double middle = pose.heading + turn / 2, c = Math.cos(middle), s = Math.sin(middle);
        pose = new Pose(pose.x + ahead * c - left * s, pose.y + ahead * s + left * c, pose.heading + turn);
    }

    /**
     * Says before START whether nobody touches the robot. As long as that is so and its wheels stand still, its heading
     * cannot change, whatever the gyro says. Hands could turn it in the air without its wheels noticing.
     */
    void rest(boolean untouched) {
        // A Pinpoint does not show at rest what it gets wrong.
        if (!untouched || isPinpoint) startWatching();
        resting = untouched;
    }

    /** Starts to look at the heading once the wheels stand still from here on. */
    private void startWatching() {
        if (seen) {
            putRight(error - errorBefore);
            placed(); // as well as anybody can know it
            checked = true;
        }
        seen = false;
        still = time = turned = awayAtRest = 0;
        partTime = partTurn = partTimes = partTurns = 0;
        parts = sumT = sumA = sumTT = sumTA = sumAA = 0;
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
        if (still < SETTLE || !creeps()) return;
        time += dt;
        if (!resting) awayAtRest += dt;
        turned += turn;
        partTime += dt;
        partTurn += turn;
        partTimes += time * dt;
        partTurns += turned * dt;
        if (partTime < PART) return;
        if (Math.abs(partTurn / partTime) > FASTEST) {
            startWatching();
            return;
        }
        double t = partTimes / partTime, a = partTurns / partTime;
        parts++;
        sumT += t;
        sumA += a;
        sumTT += t * t;
        sumTA += t * a;
        sumAA += a * a;
        partTime = partTurn = partTimes = partTurns = 0;
        if (parts >= FEW) learn();
    }

    /** Works out again what the gyro counts too much, now that more of the time without turning has been seen. */
    private void learn() {
        // The line that fits best, and how far the parts are from it.
        double tt = sumTT - sumT * sumT / parts, ta = sumTA - sumT * sumA / parts, aa = sumAA - sumA * sumA / parts;
        double creeps = ta / tt;
        double spread = Math.max(ROUGH * ROUGH, (aa - creeps * ta) / (parts - 2)) / tt;
        // The wheels do not notice a very small turn.
        double hidden = 0.5 * STILL / Math.max(0.5, Math.hypot(forwardLeft, strafeForward)) / time;
        double unsure = hidden * hidden + spread + BEST * BEST, before = doubtBefore * doubtBefore;
        double surprise = creeps - errorBefore;
        seen |= parts >= ENOUGH || surprise * surprise > CLEARLY * CLEARLY * unsure;
        if (!seen) return;
        // So far off that something must have disturbed the calibration after all.
        if (surprise * surprise > 16 * (unsure + before)) before = UNSURE * UNSURE;
        double weight = 1 / unsure, weightBefore = 1 / before;
        double better = (errorBefore * weightBefore + creeps * weight) / (weightBefore + weight);
        // It has crept like that since the wheels stopped.
        double crept = resting ? 0 : (better - error) * awayAtRest;
        move(-forwardLeft * crept, strafeForward * crept, -crept);
        error = better;
        doubt = Math.max(BEST, 1 / Math.sqrt(weightBefore + weight));
    }

    /** Takes what was found at this stop out of the way to it. */
    private void putRight(double found) {
        // It has crept like that since it calibrated. If it did not at the last stop, it only began somewhere in between.
        double onTheWay = away - awayAtRest;
        double share = found * (checked ? 0.5 : 1) * Math.min(1, LONG_AGO / Math.max(0.1, onTheWay));
        double c = Math.cos(pose.heading), s = Math.sin(pose.heading);
        pose = new Pose(pose.x + share * (awayX + (forwardLeft * c + strafeForward * s) * awayAtRest),
                pose.y + share * (awayY + (forwardLeft * s - strafeForward * c) * awayAtRest), pose.heading - share * onTheWay);
    }

    /** What the gyro was found to count too much, in degrees per second. The heading no longer has it in it. */
    public double errorDegrees() {
        return error / DEGREE;
    }

    @Override
    public boolean canCalibrateGyro() {
        return isPinpoint;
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
        startAgain(SURE);
    }

    @Override
    public boolean readFailed() {
        return sensor.readFailed();
    }

    @Override
    public boolean restarted() {
        return sensor.restarted();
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
    public Pose movedMeanwhile() {
        return sensor.movedMeanwhile();
    }

    @Override
    public Twist velocity() {
        Twist v = sensor.velocity();
        if (error == 0 || !creeps()) return v;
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
