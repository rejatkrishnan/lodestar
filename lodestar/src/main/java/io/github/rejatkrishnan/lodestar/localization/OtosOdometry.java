package io.github.rejatkrishnan.lodestar.localization;

import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.hardware.Hub;
import io.github.rejatkrishnan.lodestar.hardware.OtosIO;

/**
 * Odometry from a SparkFun OTOS. This sensor looks at the floor like a computer mouse, and it has a gyro of its own.
 *
 * <p>It only knows where it is itself, and it does not know which way somebody has mounted it. Auto Tune finds out where on the robot it
 * is, which way it points, and how long one of its inches really is. This class works out the rest. The sensor is told nothing of that,
 * because it forgets everything when its cable comes off for a moment.
 */
public final class OtosOdometry implements Odometry {
    /**
     * It begins to count this far along both of its axes, in inches. On a field, no robot gets from there to anywhere near zero. So when
     * the sensor says that it is closer to zero than the second number, it has lost its power, and has begun again by itself.
     */
    private static final double BEGINS = 200, NEAR_ZERO = 60;

    /** While it stands still it may seem to move back and forth by two of the steps in which it counts, in inches. */
    private static final double FLICKERS = 0.025;

    /** Asking it takes as long when it does not answer. After the first number of seconds it is only asked so often. */
    private static final double PATIENT = 0.5, ASKS_EVERY = 0.1;

    /** What is wrong for so many seconds is worth a word. That is sooner than others say that they miss its readings. */
    private static final double WORTH_SAYING = 0.2;

    /**
     * Its accelerometer can do without the floor for a moment, though less and less exactly. After the first number of seconds the drive
     * wheels know better. If they cannot stand in, the robot trusts it for longer, because it would have to stop otherwise.
     */
    private static final double WHEELS_AFTER = 0.2, STOPS_AFTER = 0.5;

    /** The robot has to stand still for so many seconds before the gyro calibrates again. Then it turns no more than this, in rad/s. */
    private static final double STILL_FOR = 0.15, STEADY = 0.03;

    /** Nobody rolls on further than this from one program to the next, in inches. Then somebody has carried the robot. */
    private static final double CARRIED = 40;

    private final OtosIO sensor;
    private final Clock clock;
    private final OtosIO.Reading reading = new OtosIO.Reading();
    private final RawPods raw = new RawPods();
    private final Pose movedMeanwhile;
    private PodCalibration calibration;

    private double x, y, heading; // what it has said last. The heading counts on past half a turn.
    private Pose pose = Pose.ZERO;
    private Twist velocity = Twist.ZERO;
    private boolean failed, restarted, calibrating;

    // While it does not answer, or while something is wrong with it
    private boolean strange; // it has not answered since this program began, so it is not set up either
    private boolean marked; // it really began where it was told to
    private double silentSince = Double.NaN, asksAt, floorLostAt = Double.NaN;
    private boolean spoiled;
    private String trouble;

    // After a power cut
    private boolean startsOver, calibratedAgain;
    private int powerCuts;
    private Hub hub; // that it is plugged into, or null
    private double workedAt = Double.NaN; // when it could be used last
    private boolean byHub; // the last power cut was one of the hub, which tells the drivers itself
    private double stillForward, stillStrafe, stillTurning, stillSince;

    /** @param before what read the same sensor in the last program, or null */
    public OtosOdometry(OtosIO sensor, OtosOdometry before, PodCalibration calibration, Clock clock) {
        this.sensor = sensor;
        this.clock = clock;
        raw.optical = true;
        // It has been counting since then, unless it lost its power, or another program has made it begin somewhere else.
        Pose moved = before == null || before.strange || before.startsOver || !sensor.read(reading) || isNearZero() ? null
                : before.robotAt(reading.x, reading.y, reading.heading).relativeTo(before.pose);
        movedMeanwhile = moved == null || moved.distanceTo(Pose.ZERO) > CARRIED ? null
                : new Pose(moved.x, moved.y, Angles.wrap(moved.heading));
        calibrate(calibration);
    }

    @Override
    public Pose movedMeanwhile() {
        return movedMeanwhile;
    }

    @Override
    public void calibrate(PodCalibration newCalibration) {
        calibration = newCalibration;
        begin();
        sensor.calibrate(true);
        silentSince = floorLostAt = Double.NaN;
        failed = calibrating = startsOver = spoiled = false;
        strange = !sensor.read(reading);
        marked = !isNearZero();
        update();
    }

    /** Says which hub it is plugged into. */
    public OtosOdometry at(Hub itsHub) {
        hub = itsHub;
        hub.hasOdometry();
        return this;
    }

    private void begin() {
        sensor.beginAt(BEGINS, BEGINS);
        x = y = BEGINS;
        heading = 0;
    }

    private boolean isNearZero() {
        return Math.hypot(reading.x, reading.y) < NEAR_ZERO;
    }

    @Override
    public void update() {
        restarted = false;
        double now = clock.seconds();
        if (!Double.isNaN(silentSince) && now < asksAt) return;
        failed = !sensor.read(reading);
        if (hub != null) hub.heard(now);
        if (calibrating) calibrating = sensor.isCalibrating();
        if (failed) {
            if (Double.isNaN(silentSince)) silentSince = now;
            if (now - silentSince > PATIENT) asksAt = now + ASKS_EVERY;
            if (strange) {
                trouble = "The OTOS does not answer. Check its cable, and that it is on the right I2C port in the robot configuration.";
            } else if (now - silentSince > WORTH_SAYING) {
                trouble = "The OTOS does not answer any more. Check its cable.";
            }
            return;
        }
        silentSince = Double.NaN;
        trouble = null;
        if (strange || marked && isNearZero()) {
            byHub = !strange && hub != null && hub.tookPowerFromSensor(workedAt);
            if (!byHub && !strange) powerCuts++;
            startOver();
            failed = true;
            return;
        }
        roll();
        boolean was = spoiled;
        spoiled = reading.broken || losesFloor(now);
        restarted = was && !spoiled;
        if (reading.broken) trouble = "The OTOS says that one of its two chips does not work. Switch the robot off and on.";
        if (startsOver && !spoiled && isReadyAgain(now)) {
            startsOver = false;
            restarted = true;
        }
        failed = startsOver || spoiled;
        if (failed) return;
        workedAt = now;
        pose = robotAt(x, y, heading);
        // It says how fast it moves along the axes that it began with. The robot wants to know how fast it moves itself, ahead and left.
        double way = calibration.angle - heading, c = calibration.scale * Math.cos(way), s = calibration.scale * Math.sin(way);
        double turning = reading.turning;
        velocity = new Twist(reading.vx * c - reading.vy * s + calibration.forwardLeft * turning,
                reading.vx * s + reading.vy * c - calibration.strafeForward * turning, turning);
    }

    /** Adds up how far it has moved along its own two axes, as if it were two odometry wheels. */
    private void roll() {
        double turn = Angles.wrap(reading.heading - heading), middle = heading + turn / 2, c = Math.cos(middle), s = Math.sin(middle);
        double dx = reading.x - x, dy = reading.y - y;
        double longer = Math.abs(turn) < 1e-4 ? 1 : turn / 2 / Math.sin(turn / 2); // it moved along an arc and not straight
        raw.forward += longer * (dx * c + dy * s);
        raw.strafe += longer * (dy * c - dx * s);
        raw.heading += turn;
        x = reading.x;
        y = reading.y;
        heading += turn;
    }

    /** Where the robot is when the sensor says this. */
    private Pose robotAt(double x, double y, double heading) {
        double c = calibration.scale * Math.cos(calibration.angle), s = calibration.scale * Math.sin(calibration.angle);
        double ahead = x - BEGINS, left = y - BEGINS;
        return new Pose(ahead * c - left * s, ahead * s + left * c, heading)
                .plusLocal(new Pose(-calibration.strafeForward, -calibration.forwardLeft, 0));
    }

    /** True once it has not seen the floor for too long. */
    private boolean losesFloor(double now) {
        if (reading.seesFloor) {
            floorLostAt = Double.NaN;
            return false;
        }
        if (Double.isNaN(floorLostAt)) floorLostAt = now;
        if (now - floorLostAt < (calibration.driveWheels != null ? WHEELS_AFTER : STOPS_AFTER)) return false;
        trouble = "The OTOS cannot see the floor. It has to sit 10 mm above the tiles, and its lens has to be clean.";
        return true;
    }

    /** It has been without power, or it answers for the first time. When its power came on, its gyro calibrated while the robot moved. */
    private void startOver() {
        strange = false;
        startsOver = true;
        calibratedAgain = false;
        stillSince = Double.NaN;
        begin();
    }

    /** True once its gyro has calibrated again. For that, the robot has to stand still for a second. */
    private boolean isReadyAgain(double now) {
        boolean moves = Math.abs(raw.forward - stillForward) > FLICKERS || Math.abs(raw.strafe - stillStrafe) > FLICKERS;
        // As long as it has not calibrated, it may seem to turn all the time, but not faster and slower.
        moves |= !calibratedAgain && Math.abs(reading.turning - stillTurning) > STEADY;
        if (Double.isNaN(stillSince) || moves) {
            stillForward = raw.forward;
            stillStrafe = raw.strafe;
            stillTurning = reading.turning;
            stillSince = now;
            calibratedAgain = false;
        } else if (!calibratedAgain && now - stillSince > STILL_FOR) {
            calibrateGyro();
            calibratedAgain = true;
        }
        return calibratedAgain && !calibrating;
    }

    @Override
    public String problem() {
        if (trouble != null) return trouble;
        if (powerCuts > 0) return String.format(LOST_POWER, "OTOS");
        return startsOver && !byHub ? "The OTOS answers now. It takes over once the robot has stood still for a second." : null;
    }

    @Override
    public boolean readFailed() {
        return failed;
    }

    @Override
    public boolean restarted() {
        return restarted;
    }

    @Override
    public boolean canCalibrateGyro() {
        return true;
    }

    @Override
    public void calibrateGyro() {
        sensor.calibrate(false);
        calibrating = true;
    }

    @Override
    public boolean isCalibrating() {
        return calibrating;
    }

    /** When its gyro is a little wrong, its heading creeps all the time. */
    @Override
    public boolean hidesGyroErrors() {
        return false;
    }

    @Override
    public double flickers() {
        return FLICKERS;
    }

    /** What it gets wrong depends on the tiles, and on how far above them it is. */
    @Override
    public double driftPerInch() {
        return 0.06;
    }

    @Override
    public Pose pose() {
        return pose;
    }

    @Override
    public Twist velocity() {
        return velocity;
    }

    /** Here {@link Odometry.RawPods#forward} and {@link Odometry.RawPods#strafe} are the ways along its own two axes. */
    @Override
    public RawPods raw() {
        return raw;
    }
}
