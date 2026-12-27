package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection;
import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.hardware.Encoder;
import io.github.rejatkrishnan.lodestar.hardware.Hub;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.Odometry;
import io.github.rejatkrishnan.lodestar.localization.PodCalibration;
import java.util.function.DoubleSupplier;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

/** Odometry computed on a goBILDA Pinpoint, which reads its two wheels and its gyro over 1000 times a second. */
final class PinpointOdometry implements Odometry {
    /** Its wheels stand still while they roll less than this, in inches, and for this many seconds. */
    private static final double STILL = 0.01, STILL_FOR = 0.15;

    /** Asking a Pinpoint takes as long when it does not answer. After the first number of seconds it is only asked so often. */
    private static final double PATIENT = 0.5, ASKS_EVERY = 0.1;

    /** What is wrong for so many seconds is worth a word. That is sooner than others say that they miss its readings. */
    private static final double WORTH_SAYING = 0.2;

    /**
     * Its position is no longer right after it has not seen one of its wheels for so many seconds. The drive wheels know better where the
     * robot is, however short that was. Without them, it does less harm to pass over a moment.
     */
    private static final double SPOILS = 0.05;

    /** When nobody has asked it for so many seconds, it may have been without power in between, and have calibrated its gyro, too. */
    private static final double MISSED = 0.2;

    /** A wheel that rolls this far, in inches, is plugged in, whatever the Pinpoint says. */
    private static final double COUNTS = 0.2;

    // What a Pinpoint has said last, and how it was set up. It goes on counting while no OpMode runs.
    private static Pose lastRead;
    private static PodCalibration lastSetUp;

    // Whether it has seen both of its wheels since the app was started. If not, perhaps it cannot see this kind of wheel.
    private static boolean seesWheels;
    private static final Wheel X = new Wheel(), Y = new Wheel();

    private final GoBildaPinpointDriver pinpoint;
    private final OdometryPod pod;
    private final Clock clock;
    private final RawPods raw = new RawPods();
    private PodCalibration calibration;
    private final Pose movedMeanwhile;

    private Pose pose = Pose.ZERO;
    private Twist velocity = Twist.ZERO;
    private double lastTime = Double.NaN, calibratingSince = Double.NaN;
    private boolean failed;

    // While it does not answer, or while something is wrong with it
    private boolean strange; // it has not answered since this program began, so it is not set up either
    private double heardAt, silentSince = Double.NaN, asksAt, faultSince = Double.NaN;
    private String trouble;

    // After a power cut
    private boolean remembers; // false if it cannot say how it is set up
    private boolean interrupted, startsOver, calibratedAgain, restarted;
    private int forgot, powerCuts, restarts;
    private Hub hub; // that it is plugged into, or null
    private boolean byHub; // the last power cut was one of the hub, which tells the drivers itself
    private double stillForward, stillStrafe, stillSince;
    private boolean wheelsCount, noX, noY; // whether the numbers in raw are what its wheels have rolled, and which one it does not see

    // The Pinpoint reports velocity along its own fixed axes. Firmware could differ, so check that
    // against how the position changes and use whichever reading of it fits.
    private double fixedMiss, robotMiss;

    /** One of its two wheels. */
    private static final class Wheel {
        private int seenAt; // what it had counted when the Pinpoint saw it last
        private boolean counts; // although the Pinpoint does not see it

        boolean isMissing(boolean seen, int count, double enough) {
            if (seen) seenAt = count;
            else if (Math.abs(count - seenAt) > enough) counts = true;
            return !seen && !counts;
        }
    }

    PinpointOdometry(GoBildaPinpointDriver pinpoint, OdometryPod pod, PodCalibration calibration, Clock clock) {
        this.pinpoint = pinpoint;
        this.pod = pod;
        this.clock = clock;
        movedMeanwhile = lastRead == null ? null : RollsOut.until(() -> movedSince(lastRead, lastSetUp));
        calibrate(calibration);
    }

    /** Says which hub it is plugged into. */
    PinpointOdometry at(Hub itsHub) {
        hub = itsHub;
        hub.hasOdometry();
        return this;
    }

    /** Afterwards it is as if the app had just been started. */
    static void forget() {
        lastRead = null;
        seesWheels = X.counts = Y.counts = false;
    }

    /** Null if it lost its power in the meantime, or if another program has set it to zero. */
    private Pose movedSince(Pose before, PodCalibration setUp) {
        pinpoint.update();
        if (!answered() || hasForgotten(setUp)) return null;
        Pose now = new Pose(pinpoint.getPosX(DistanceUnit.INCH), pinpoint.getPosY(DistanceUnit.INCH),
                pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS));
        boolean isZero = now.distanceTo(Pose.ZERO) < 0.05 && Math.abs(now.heading) < 0.002;
        return isZero || Double.isNaN(now.x + now.y + now.heading) ? null : now.relativeTo(before);
    }

    @Override
    public Pose movedMeanwhile() {
        return movedMeanwhile;
    }

    private void setUp() {
        PodCalibration c = calibration;
        pinpoint.setEncoderResolution(pod.ticksPerInch, DistanceUnit.INCH);
        pinpoint.setOffsets(c.forwardLeft, c.strafeForward, DistanceUnit.INCH);
        pinpoint.setEncoderDirections(
                c.forwardReversed ? EncoderDirection.REVERSED : EncoderDirection.FORWARD,
                c.strafeReversed ? EncoderDirection.REVERSED : EncoderDirection.FORWARD);
    }

    /** The gyro calibrates for about a quarter of a second. This only happens during INIT, and when Auto Tune begins. */
    private void waitUntilReady() {
        double start = Clock.SYSTEM.seconds(); // the real time, also in tests
        try {
            Thread.sleep(300);
            while (Clock.SYSTEM.seconds() - start < 1.5) {
                pinpoint.update();
                if (answered() && pinpoint.getDeviceStatus() != DeviceStatus.CALIBRATING) return;
                Thread.sleep(10);
            }
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    /**
     * When a read fails, the SDK hands over zeros, as if the robot were back where it started. It says so only for
     * old Pinpoints. One that answers says that it is ready, and how long its own loop took. Zeros say neither.
     */
    private boolean answered() {
        DeviceStatus status = pinpoint.getDeviceStatus();
        return status != DeviceStatus.FAULT_BAD_READ
                && (status != DeviceStatus.NOT_READY || pinpoint.getLoopTime() > 0);
    }

    @Override
    public boolean readFailed() {
        return failed;
    }

    @Override
    public boolean restarted() {
        return restarted;
    }

    /** What it says is wrong with it, in words, or null. */
    private String fault() {
        DeviceStatus status = pinpoint.getDeviceStatus();
        noX = noY = false;
        if (status == DeviceStatus.READY) seesWheels = true;
        if (status == DeviceStatus.FAULT_IMU_RUNAWAY) return "The Pinpoint says that its gyro does not work. Switch the robot off and on.";
        boolean none = status == DeviceStatus.FAULT_NO_PODS_DETECTED;
        double enough = COUNTS * pod.ticksPerInch;
        noX = X.isMissing(!none && status != DeviceStatus.FAULT_X_POD_NOT_DETECTED, pinpoint.getEncoderX(), enough);
        noY = Y.isMissing(!none && status != DeviceStatus.FAULT_Y_POD_NOT_DETECTED, pinpoint.getEncoderY(), enough);
        if (noX && noY) return "The Pinpoint cannot see its odometry wheels. Check their cables.";
        return noX || noY ? "The Pinpoint cannot see the odometry wheel on its " + (noX ? "X" : "Y") + " port. Check that cable." : null;
    }

    /** Its counts have begun again from somewhere else. That does not mean that its wheels roll. */
    private void lookAtWheels() {
        X.seenAt = pinpoint.getEncoderX();
        Y.seenAt = pinpoint.getEncoderY();
    }

    @Override
    public String problem() {
        if (trouble != null) return trouble;
        if (powerCuts > 0) return String.format(LOST_POWER, "Pinpoint");
        return startsOver && !byHub ? "The Pinpoint answers now. It takes over once the robot has stood still for half a second." : null;
    }

    /** They count again as soon as it answers, long before its gyro is ready. */
    @Override
    public Encoder[] wheels() {
        return new Encoder[] {wheel(() -> noX ? Double.NaN : raw.forward), wheel(() -> noY ? Double.NaN : raw.strafe)};
    }

    private Encoder wheel(DoubleSupplier rolled) {
        return new Encoder() {
            @Override
            public double getAsDouble() {
                return wheelsCount ? rolled.getAsDouble() : Double.NaN;
            }

            @Override
            public int restarts() {
                return restarts;
            }
        };
    }

    @Override
    public boolean canCalibrateGyro() {
        return true;
    }

    @Override
    public void calibrateGyro() {
        pinpoint.recalibrateIMU();
        calibratingSince = clock.seconds();
    }

    @Override
    public boolean isCalibrating() {
        return !Double.isNaN(calibratingSince);
    }

    @Override
    public void calibrate(PodCalibration newCalibration) {
        calibration = newCalibration;
        setUp();
        pinpoint.resetPosAndIMU();
        waitUntilReady();
        calibratingSince = silentSince = faultSince = Double.NaN;
        lastTime = Double.NaN;
        interrupted = startsOver = failed = false;
        strange = !answered();
        remembers = !strange && !hasForgotten(calibration);
        lookAtWheels();
        heardAt = clock.seconds();
        update();
    }

    /** True if it is not set up as it was. When it loses its power, it forgets everything. */
    private boolean hasForgotten(PodCalibration setUp) {
        return Math.abs(pinpoint.getXOffset(DistanceUnit.INCH) - setUp.forwardLeft) > 0.01
                || Math.abs(pinpoint.getYOffset(DistanceUnit.INCH) - setUp.strafeForward) > 0.01;
    }

    /**
     * It answers again after it did not. If it was without power, it now counts from zero, perhaps with a wheel the wrong
     * way round, and its gyro calibrated while the robot moved. Then it has to be set up again.
     */
    private void lookForPowerCut() {
        if (!hasForgotten(calibration)) {
            interrupted = false;
        } else if (++forgot >= 2) { // this could have been a failed read as well
            byHub = hub != null && hub.tookPowerFromSensor(lastTime);
            if (!byHub) powerCuts++;
            startOver();
        }
    }

    private void startOver() {
        strange = interrupted = false;
        startsOver = true;
        restarts++;
        calibratedAgain = false;
        stillSince = Double.NaN;
        setUp();
        lookAtWheels();
    }

    /** True once its gyro has calibrated again. For that, the robot has to stand still for about half a second. */
    private boolean isReadyAgain(double now) {
        boolean still = Math.abs(raw.forward - stillForward) < STILL && Math.abs(raw.strafe - stillStrafe) < STILL;
        if (Double.isNaN(stillSince) || !still) {
            stillForward = raw.forward;
            stillStrafe = raw.strafe;
            stillSince = now;
            calibratedAgain = false;
        } else if (!calibratedAgain && now - stillSince > STILL_FOR) {
            calibrateGyro();
            calibratedAgain = true;
        }
        return calibratedAgain && !isCalibrating();
    }

    @Override
    public void update() {
        restarted = wheelsCount = false;
        double before = clock.seconds();
        if (!Double.isNaN(silentSince) && before < asksAt) return;
        pinpoint.update();
        double now = clock.seconds();
        if (hub != null) hub.heard(before);
        double x = pinpoint.getPosX(DistanceUnit.INCH), y = pinpoint.getPosY(DistanceUnit.INCH);
        double h = pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS);
        double vx = pinpoint.getVelX(DistanceUnit.INCH), vy = pinpoint.getVelY(DistanceUnit.INCH);
        double w = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
        failed = !answered() || Double.isNaN(x + y + h + vx + vy + w);
        // It takes about a quarter of a second to calibrate. If it never says that it is done, the match goes on anyway.
        boolean calibrated = !failed && pinpoint.getDeviceStatus() != DeviceStatus.CALIBRATING;
        if (now - calibratingSince > (calibrated ? 0.3 : 1)) calibratingSince = Double.NaN;
        if (failed) {
            if (Double.isNaN(silentSince)) silentSince = now;
            if (now - silentSince > PATIENT) asksAt = now + ASKS_EVERY;
            if (strange) {
                trouble = "The Pinpoint does not answer. Check its cable, and that it is on the right I2C port in the robot configuration.";
            } else if (now - silentSince > WORTH_SAYING) {
                trouble = "The Pinpoint does not answer any more. Check its cable.";
            }
            interrupted = remembers;
            forgot = 0;
            return;
        }
        silentSince = Double.NaN;
        trouble = null;
        // No reading fails when it is without power for less time than a loop takes. But then it calibrates although nobody has asked for that.
        boolean odd = !calibrated && !isCalibrating() || now - heardAt > MISSED;
        heardAt = now;
        if (odd && !interrupted && !startsOver) {
            interrupted = remembers;
            forgot = 0;
        }
        if (strange) startOver();
        else if (interrupted) lookForPowerCut();
        raw.forward = pinpoint.getEncoderX() / pod.ticksPerInch;
        raw.strafe = pinpoint.getEncoderY() / pod.ticksPerInch;
        raw.heading = h;
        String fault = fault();
        wheelsCount = calibrated && !interrupted;
        boolean first = Double.isNaN(lastTime), standIn = calibration.driveWheels != null;
        if (fault == null) {
            restarted = now - faultSince > (standIn ? 0 : SPOILS);
            faultSince = Double.NaN;
        } else {
            if (Double.isNaN(faultSince)) faultSince = now;
            if (first || now - faultSince > WORTH_SAYING) trouble = fault;
        }
        // If it has never seen its wheels, that may be wrong. The drive wheels can stand in until one of them rolls. Without them the robot
        // would never move. When a program begins, nothing has gone wrong yet, and Auto Tune sees for itself which wheel rolls.
        boolean spoiled = fault != null && !first && (seesWheels || standIn);
        if (startsOver && !spoiled && isReadyAgain(now)) {
            startsOver = false;
            restarted = true;
            remembers = !hasForgotten(calibration);
        }
        failed = interrupted || startsOver || spoiled;
        if (failed) return;

        double c = Math.cos(h), s = Math.sin(h);
        double dt = now - lastTime;
        if (dt > 0.002 && dt < 0.1) {
            double mx = (x - pose.x) / dt, my = (y - pose.y) / dt;
            double keep = 1 - dt / 2;
            fixedMiss = keep * fixedMiss + sq(vx - mx) + sq(vy - my);
            robotMiss = keep * robotMiss + sq(vx * c - vy * s - mx) + sq(vx * s + vy * c - my);
        }
        velocity = robotMiss < 0.5 * fixedMiss
                ? new Twist(vx, vy, w)
                : new Twist(vx * c + vy * s, -vx * s + vy * c, w);
        pose = lastRead = new Pose(x, y, h);
        lastSetUp = calibration;
        lastTime = now;
    }

    private static double sq(double v) {
        return v * v;
    }

    @Override
    public Pose pose() {
        return pose;
    }

    @Override
    public Twist velocity() {
        return velocity;
    }

    @Override
    public RawPods raw() {
        return raw;
    }
}
