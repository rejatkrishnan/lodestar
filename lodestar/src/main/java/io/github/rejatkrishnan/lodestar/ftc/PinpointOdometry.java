package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection;
import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.Odometry;
import io.github.rejatkrishnan.lodestar.localization.PodCalibration;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

/** Odometry computed on a goBILDA Pinpoint, which reads its two wheels and its gyro over 1000 times a second. */
final class PinpointOdometry implements Odometry {
    /** Its wheels stand still while they roll less than this, in inches, and for this many seconds. */
    private static final double STILL = 0.01, STILL_FOR = 0.15;

    // What a Pinpoint has said last, and how it was set up. It goes on counting while no OpMode runs.
    private static Pose lastRead;
    private static PodCalibration lastSetUp;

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

    // After a power cut
    private boolean remembers; // false if it cannot say how it is set up
    private boolean interrupted, startsOver, calibratedAgain, restarted;
    private int forgot, powerCuts;
    private double stillForward, stillStrafe, stillSince;

    // The Pinpoint reports velocity along its own fixed axes. Firmware could differ, so check that
    // against how the position changes and use whichever reading of it fits.
    private double fixedMiss, robotMiss;

    PinpointOdometry(GoBildaPinpointDriver pinpoint, OdometryPod pod, PodCalibration calibration, Clock clock) {
        this.pinpoint = pinpoint;
        this.pod = pod;
        this.clock = clock;
        movedMeanwhile = lastRead == null ? null : movedSince(lastRead, lastSetUp);
        calibrate(calibration);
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

    /** The gyro calibrates for about a quarter of a second. This only happens during INIT. */
    private void waitUntilReady() {
        double start = Clock.SYSTEM.seconds(); // the real time, also in tests
        try {
            Thread.sleep(300);
            while (Clock.SYSTEM.seconds() - start < 1.5) {
                pinpoint.update();
                if (pinpoint.getDeviceStatus() == DeviceStatus.READY) return;
                Thread.sleep(10);
            }
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            return;
        }
        if (!answered()) {
            throw new IllegalStateException("The Pinpoint does not answer. Check its cable, and that it is on the right"
                    + " I2C port in the robot configuration.");
        }
        DeviceStatus status = pinpoint.getDeviceStatus();
        if (status == DeviceStatus.FAULT_X_POD_NOT_DETECTED || status == DeviceStatus.FAULT_Y_POD_NOT_DETECTED
                || status == DeviceStatus.FAULT_NO_PODS_DETECTED) {
            throw new IllegalStateException("The Pinpoint cannot see "
                    + (status == DeviceStatus.FAULT_X_POD_NOT_DETECTED ? "the wheel on its X port"
                            : status == DeviceStatus.FAULT_Y_POD_NOT_DETECTED ? "the wheel on its Y port"
                            : "either odometry wheel") + ". Check the cable.");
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

    @Override
    public String problem() {
        return powerCuts == 0 ? null : "The Pinpoint lost its power for a moment, so the robot may be a few inches off from now"
                + " on. Check the Pinpoint's cable.";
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
        calibratingSince = Double.NaN;
        lastTime = Double.NaN;
        interrupted = startsOver = false;
        remembers = !hasForgotten(calibration);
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
            interrupted = false;
            startsOver = true;
            calibratedAgain = false;
            stillSince = Double.NaN;
            powerCuts++;
            setUp();
        }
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
        restarted = false;
        pinpoint.update();
        double now = clock.seconds();
        double x = pinpoint.getPosX(DistanceUnit.INCH), y = pinpoint.getPosY(DistanceUnit.INCH);
        double h = pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS);
        double vx = pinpoint.getVelX(DistanceUnit.INCH), vy = pinpoint.getVelY(DistanceUnit.INCH);
        double w = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
        failed = !answered() || Double.isNaN(x + y + h + vx + vy + w);
        // It takes about a quarter of a second to calibrate. If it never says that it is done, the match goes on anyway.
        boolean calibrated = !failed && pinpoint.getDeviceStatus() != DeviceStatus.CALIBRATING;
        if (now - calibratingSince > (calibrated ? 0.3 : 1)) calibratingSince = Double.NaN;
        if (failed) {
            interrupted = remembers;
            forgot = 0;
            return;
        }
        if (interrupted) lookForPowerCut();
        raw.forward = pinpoint.getEncoderX() / pod.ticksPerInch;
        raw.strafe = pinpoint.getEncoderY() / pod.ticksPerInch;
        raw.heading = h;
        if (startsOver && isReadyAgain(now)) {
            startsOver = false;
            restarted = true;
        }
        failed = interrupted || startsOver;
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
