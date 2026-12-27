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
 *
 * <p>There is one point beside the robot, or below it, around which it can turn without them noticing. No robot turns around that by
 * itself, but one that its own motors press into a corner may. So nothing counts as long as they push.
 */
public final class SteadyGyro implements Odometry {
    static final double DEGREE = Math.PI / 180;

    /** The odometry wheels stand still as long as they roll less than this, in inches, and less than they flicker. */
    private static final double STILL = 0.005;

    /** They have to stand still for this long first. The heading is then looked at in parts this long, in seconds. */
    private static final double SETTLE = 0.1, PART = 0.07;

    /** So many parts show how quickly the heading creeps. */
    private static final int FEW = 2;

    /** That counts once it is known this well, or if it is so many times more than it can seem to creep by chance. */
    private static final double KNOWN = 0.035 * DEGREE, CLEARLY = 3;

    /** How far off the heading in the middle of a part is at least, and how much of {@link #STILL} may hide a turn. */
    private static final double ROUGH = 0.007 * DEGREE, HIDES = 0.35;

    /** How much of what a stop has shown, but not clearly, still counts at the next one. */
    private static final double REMEMBERS = 0.8;

    /** No gyro creeps faster than this, so then the robot really turns. A robot that trembles may do this much in one step. */
    private static final double FASTEST = 2 * DEGREE, TREMBLES = 0.05 * DEGREE;

    /**
     * How much a gyro may creep in a second: when it calibrated undisturbed, when nobody knows, and at the very best. The
     * one in the hub keeps calibrating by itself.
     */
    private static final double SURE = 0.03 * DEGREE, UNSURE = 0.5 * DEGREE, BEST = 0.008 * DEGREE, HUB = 0.05 * DEGREE;

    /**
     * Once its motors have been off for so many seconds, a robot hardly turns any more. If its odometry flickers too much to show how far,
     * the heading has turned by no more than the second number since then. Usually it is about the third one, as the logs of a real robot
     * say, and between INIT and START, when nobody touches the robot, no more than the last one.
     */
    private static final double OFF = 0.15, BY_ITSELF = 0.1 * DEGREE, USUALLY = 0.06 * DEGREE, UNTOUCHED = 0.01 * DEGREE;

    /** How long ago a gyro may have crept as it does now, in seconds. What it did before that, nobody can tell. */
    private static final double LONG_AGO = 10;

    private final SafeOdometry sensor;
    private final Clock clock;
    private final boolean on, calibrates, hides;
    private final double stillUpTo; // inches that the wheels may roll while the robot stands still
    private double forwardLeft, strafeForward;

    /** How far from the middle of the robot its wheels are, in inches. */
    private double lever;

    private final RawPods steady = new RawPods();
    private Pose sensed; // what the sensor says
    private Pose pose; // the same movements with a gyro that does not creep
    private double readAt, turn;
    private double forwardWas, strafeWas; // at the last reading
    private boolean resting;
    private boolean doubtful; // whether the wheels show that the robot moves
    private double pushedAt = Double.NaN; // when the motors pushed last. As long as nobody says that, they may push all the time

    /** What the gyro counts too much, in radians per second, and how far off that may be. */
    private double error, doubt;

    /** False until the gyro has shown for the first time since it calibrated how quickly it creeps. */
    private boolean checked;

    /** True once it has shown it at this stop. */
    private boolean seen;

    // How far one more radian per second would have turned and moved the robot since somebody last knew where it was.
    private double away, awayX, awayY;

    // Since the wheels stopped. A Pinpoint hides its error, and only shows it while the heading changes.
    private double forwardAt, strafeAt, still;
    private double time, turned; // so far, as the gyro says
    private double kept; // how much of that turn the wheels can have missed
    private double pushed; // how far the robot may have turned because its motors pushed
    private double slope, unsure; // what the parts say, in radians per second, and its variance
    private double partTime, partTurn, partTimes, partTurns; // in the latest part, and their sums to find its middle
    private double parts, sumT, sumA, sumTT, sumTA, sumAA; // for the line through the middles of all parts
    private double errorBefore, doubtBefore;

    // What earlier stops have shown that were too short to be sure: the sum of the weights, and of what they weigh.
    private double hints, hinted;

    /** @param pods where the odometry wheels are */
    public SteadyGyro(SafeOdometry sensor, PodCalibration pods, Clock clock) {
        this.sensor = sensor;
        this.clock = clock;
        on = sensor.needsSteadyGyro();
        calibrates = sensor.canCalibrateGyro();
        hides = sensor.hidesGyroErrors();
        stillUpTo = STILL + sensor.flickers();
        locate(pods);
    }

    private void locate(PodCalibration pods) {
        forwardLeft = pods.forwardLeft;
        strafeForward = pods.strafeForward;
        lever = Math.max(0.5, Math.hypot(forwardLeft, strafeForward));
        // Drive wheels count in much larger steps, and their gears have some play. So a turn of two ticks can stay hidden.
        if (sensor.usesDriveWheels() && pods.driveWheels != null) lever = STILL * pods.driveWheels.turning / 2;
        sensed = pose = sensor.pose();
        readAt = clock.seconds();
        forget();
    }

    private void forget() {
        error = 0;
        startAgain(calibrates ? UNSURE : HUB);
    }

    private void startAgain(double newDoubt) {
        doubt = newDoubt;
        seen = false;
        parts = hints = hinted = 0;
        startWatching();
        placed();
        checked = false;
    }

    @Override
    public void placed() {
        away = awayX = awayY = 0;
    }

    /** True if the heading comes from a gyro alone. Three odometry wheels know it by themselves. */
    boolean watchesGyro() {
        return on;
    }

    /** True unless the gyro hides what it gets wrong right now. */
    private boolean creeps() {
        return turn != 0 || !hides;
    }

    @Override
    public void update() {
        sensor.update();
        if (sensor.readFailed()) return;
        double now = clock.seconds(), dt = now - readAt;
        readAt = now;
        Pose next = sensor.pose();
        turn = next.heading - sensed.heading;
        // While its wheels stand still, the robot does not turn, whatever the gyro says.
        boolean rolled = on && rolled(), pushes = now - pushedAt < OFF - SETTLE;
        boolean drives = on && (doubtful || pushes || drivesOn() || Math.abs(turn) > FASTEST * dt + TREMBLES);
        if (drives) startWatching();
        boolean stands = on && (resting ? !rolled : !drives);
        double extra = stands ? turn : creeps() ? error * dt : 0;
        Pose before = pose;
        if (extra == 0 && pose == sensed) {
            sensed = pose = next;
        } else {
            // A turn that is not real also moves the position, because the wheels are not in the middle of the robot.
            double middle = sensed.heading + turn / 2, c = Math.cos(middle), s = Math.sin(middle);
            double dx = next.x - sensed.x, dy = next.y - sensed.y;
            sensed = next;
            move(dx * c + dy * s - forwardLeft * extra, dy * c - dx * s + strafeForward * extra, turn - extra);
        }
        if (!on) return;
        if (sensor.restarted()) forget();
        else if (sensor.isCalibrating()) startWatching(); // it creeps in another way afterwards
        else if (!drives) watch(dt);
        else if (!resting) addUp(before, creeps() ? dt : 0);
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

    /** True once a wheel has rolled further than one that stands still. */
    private boolean drivesOn() {
        RawPods raw = sensor.raw();
        return Math.abs(raw.forward - forwardAt) > stillUpTo || Math.abs(raw.strafe - strafeAt) > stillUpTo;
    }

    private void move(double ahead, double left, double turn) {
        double middle = pose.heading + turn / 2, c = Math.cos(middle), s = Math.sin(middle);
        pose = new Pose(pose.x + ahead * c - left * s, pose.y + ahead * s + left * c, pose.heading + turn);
    }

    /** Lets the robot have turned this far at this stop. */
    private void keep(double turn) {
        double more = turn - kept;
        kept = turn;
        if (more != 0) move(forwardLeft * more, -strafeForward * more, more);
    }

    /**
     * Says before START whether nobody touches the robot. As long as that is so and its wheels stand still, its heading
     * cannot change, whatever the gyro says. Hands could turn it in the air without its wheels noticing.
     */
    void rest(boolean untouched) {
        // A Pinpoint does not show at rest what it gets wrong.
        if (!untouched || hides) startWatching();
        resting = untouched;
    }

    /** Starts to look at the heading once the wheels stand still from here on. */
    private void startWatching() {
        if (seen) {
            putRight(error - errorBefore);
            if (doubt < KNOWN) placed(); // otherwise the next stop may tell more about the way to this one too
            checked = true;
            hints = hinted = 0;
        } else if (parts >= FEW) {
            hints = REMEMBERS * hints + 1 / unsure;
            hinted = REMEMBERS * hinted + slope / unsure;
        }
        seen = false;
        still = time = turned = kept = pushed = 0;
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
        still += dt;
        if (!creeps()) return;
        time += dt;
        turned += turn;
        if (still > SETTLE) {
            partTime += dt;
            partTurn += turn;
            partTimes += time * dt;
            partTurns += turned * dt;
            if (partTime >= PART) endPart();
        }
        if (resting || still == 0) return;
        if (!(readAt - pushedAt > OFF)) pushed += Math.abs(turn) + Math.abs(error) * dt;
        double missed = missed();
        keep(Math.max(-missed, Math.min(missed, turned - error * time)));
    }

    /** How far the robot can have turned at this stop without its wheels showing that, in radians. */
    private double missed() {
        double exactly = 2 * STILL / lever;
        if (sensor.flickers() == 0) return exactly;
        return Math.min(2 * stillUpTo / lever, Math.min(exactly, BY_ITSELF) + pushed);
    }

    /** How far it usually has turned then, in radians. */
    private double usuallyMissed() {
        if (sensor.flickers() == 0) return HIDES * missed() / 2;
        return resting ? UNTOUCHED : Math.hypot(USUALLY, HIDES * pushed);
    }

    private void endPart() {
        if (Math.abs(partTurn / partTime) > FASTEST) {
            if (!resting) keep(turned - error * time);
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
        slope = ta / tt;
        double spread = Math.max(ROUGH * ROUGH, parts > 2 ? (aa - slope * ta) / (parts - 2) : 0) / tt;
        double hidden = usuallyMissed() / (parts * PART);
        unsure = hidden * hidden + spread + BEST * BEST;
        double weight = hints + 1 / unsure, says = (hinted + slope / unsure) / weight;
        double before = doubtBefore * doubtBefore, surprise = says - errorBefore;
        // So far off that something must have disturbed the calibration after all.
        boolean disturbed = surprise * surprise > CLEARLY * CLEARLY * (1 / weight + before);
        // Once it is known to be wrong, though only roughly, everything counts that tells it twice as well.
        boolean clearer = checked && weight * before > 4;
        seen |= disturbed || clearer || weight * KNOWN * KNOWN > 1;
        if (!seen) return;
        if (disturbed) before = UNSURE * UNSURE;
        error = (errorBefore / before + says * weight) / (1 / before + weight);
        doubt = Math.max(BEST, 1 / Math.sqrt(1 / before + weight));
    }

    /** Takes what was found at this stop out of the way to it. */
    private void putRight(double found) {
        // It has crept like that since it calibrated. If it surely did not at the last stop, it only began somewhere in between.
        double share = found * (checked && doubtBefore < KNOWN ? 0.5 : 1) * Math.min(1, LONG_AGO / Math.max(0.1, away));
        pose = new Pose(pose.x + share * awayX, pose.y + share * awayY, pose.heading - share * away);
    }

    /** What the gyro was found to count too much, in degrees per second. The heading no longer has it in it. */
    public double errorDegrees() {
        return error / DEGREE;
    }

    @Override
    public boolean canCalibrateGyro() {
        return calibrates;
    }

    @Override
    public boolean hidesGyroErrors() {
        return hides;
    }

    @Override
    public double flickers() {
        return sensor.flickers();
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

    /** Nobody touched the robot while the gyro calibrated. So it hardly creeps, unless it has clearly shown since then that it does. */
    void trustCalibration() {
        placed();
        error = errorBefore;
        doubt = doubtBefore = SURE;
        seen = checked = false;
        if (parts >= FEW) learn();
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
    public Twist unseen() {
        return sensor.unseen();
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
        return withoutCreep(sensor.velocity());
    }

    @Override
    public Twist unchecked() {
        return withoutCreep(sensor.unchecked());
    }

    private Twist withoutCreep(Twist v) {
        if (error == 0 || !creeps()) return v;
        return new Twist(v.vx - forwardLeft * error, v.vy + strafeForward * error, v.omega - error);
    }

    /** How fast the robot turns if the gyro is right, in radians per second. */
    double sensedTurning() {
        return sensor.velocity().omega;
    }

    /** As the sensor says it, but with a heading that does not creep. If the sensor hides that it creeps, that is not known yet. */
    @Override
    public RawPods raw() {
        RawPods raw = sensor.raw();
        if (hides || raw == null) return raw;
        steady.forward = raw.forward;
        steady.forwardRight = raw.forwardRight;
        steady.strafe = raw.strafe;
        steady.heading = raw.heading + pose.heading - sensed.heading;
        steady.ticks = raw.ticks;
        steady.optical = raw.optical;
        return steady;
    }

    @Override
    public double blur() {
        return sensor.blur();
    }

    @Override
    public double driftPerInch() {
        return sensor.driftPerInch();
    }

    @Override
    public boolean usesDriveWheels() {
        return sensor.usesDriveWheels();
    }

    @Override
    public void pushed(double[] powers) {
        boolean any = false;
        for (double p : powers) any |= p != 0;
        if (any || Double.isNaN(pushedAt)) pushedAt = clock.seconds();
        sensor.pushed(powers);
    }

    @Override
    public void doubtWheels(boolean doubtful) {
        this.doubtful = doubtful;
    }

    @Override
    public void calibrate(PodCalibration calibration) {
        sensor.calibrate(calibration);
        locate(calibration);
    }
}
