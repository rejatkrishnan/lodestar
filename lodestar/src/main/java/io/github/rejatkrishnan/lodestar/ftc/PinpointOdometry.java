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
    private final GoBildaPinpointDriver pinpoint;
    private final OdometryPod pod;
    private final RawPods raw = new RawPods();

    private Pose pose = Pose.ZERO;
    private Twist velocity = Twist.ZERO;
    private double lastTime = Double.NaN, calibratingSince = Double.NaN;
    private boolean failed;

    // The Pinpoint reports velocity along its own fixed axes. Firmware could differ, so check that
    // against how the position changes and use whichever reading of it fits.
    private double fixedMiss, robotMiss;

    PinpointOdometry(GoBildaPinpointDriver pinpoint, OdometryPod pod, PodCalibration calibration) {
        this.pinpoint = pinpoint;
        this.pod = pod;
        pinpoint.setEncoderResolution(pod.ticksPerInch, DistanceUnit.INCH);
        configure(calibration);
        pinpoint.resetPosAndIMU();
        waitUntilReady();
        update();
    }

    private void configure(PodCalibration c) {
        pinpoint.setOffsets(c.forwardLeft, c.strafeForward, DistanceUnit.INCH);
        pinpoint.setEncoderDirections(
                c.forwardReversed ? EncoderDirection.REVERSED : EncoderDirection.FORWARD,
                c.strafeReversed ? EncoderDirection.REVERSED : EncoderDirection.FORWARD);
    }

    /** The gyro calibrates for about a quarter of a second. This only happens during INIT. */
    private void waitUntilReady() {
        double start = Clock.SYSTEM.seconds();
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
    public boolean canCalibrateGyro() {
        return true;
    }

    @Override
    public void calibrateGyro() {
        pinpoint.recalibrateIMU();
        calibratingSince = Clock.SYSTEM.seconds();
    }

    @Override
    public boolean isCalibrating() {
        return !Double.isNaN(calibratingSince);
    }

    @Override
    public void calibrate(PodCalibration calibration) {
        configure(calibration);
        pinpoint.resetPosAndIMU();
        waitUntilReady();
        calibratingSince = Double.NaN;
        lastTime = Double.NaN;
        update();
    }

    @Override
    public void update() {
        pinpoint.update();
        double now = Clock.SYSTEM.seconds();
        double x = pinpoint.getPosX(DistanceUnit.INCH), y = pinpoint.getPosY(DistanceUnit.INCH);
        double h = pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS);
        double vx = pinpoint.getVelX(DistanceUnit.INCH), vy = pinpoint.getVelY(DistanceUnit.INCH);
        double w = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
        failed = !answered() || Double.isNaN(x + y + h + vx + vy + w);
        // It takes about a quarter of a second to calibrate. If it never says that it is done, the match goes on anyway.
        boolean calibrated = !failed && pinpoint.getDeviceStatus() != DeviceStatus.CALIBRATING;
        if (now - calibratingSince > (calibrated ? 0.3 : 1)) calibratingSince = Double.NaN;
        if (failed) return;
        raw.forward = pinpoint.getEncoderX() / pod.ticksPerInch;
        raw.strafe = pinpoint.getEncoderY() / pod.ticksPerInch;
        raw.heading = h;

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
        pose = new Pose(x, y, h);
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
