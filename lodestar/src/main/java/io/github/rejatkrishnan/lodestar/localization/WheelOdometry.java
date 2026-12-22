package io.github.rejatkrishnan.lodestar.localization;

import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import java.util.function.DoubleSupplier;

/**
 * Two or three odometry wheels read straight from encoder ports.
 *
 * <p>With two wheels the heading comes from a gyro. With three it comes from the difference between the
 * two forward wheels, which is fast and never drifts while the robot is still.
 *
 * <p>Between readings the robot is assumed to drive a circular arc, which is exact when its velocity is
 * steady, rather than a straight line.
 */
public final class WheelOdometry implements Odometry {
    private final DoubleSupplier forward, forwardRight, strafe, gyro;
    private final Clock clock;
    private final RawPods raw = new RawPods();
    private PodCalibration calibration;

    private double lastForward, lastRight, lastStrafe, lastHeading;
    private double x, y, heading;
    private double lastTime = Double.NaN;
    private Twist velocity = Twist.ZERO;

    private WheelOdometry(
            DoubleSupplier forward, DoubleSupplier forwardRight, DoubleSupplier strafe,
            DoubleSupplier gyro, PodCalibration calibration, Clock clock) {
        this.forward = forward;
        this.forwardRight = forwardRight;
        this.strafe = strafe;
        this.gyro = gyro;
        this.calibration = calibration;
        this.clock = clock;
    }

    /** Two wheels and a gyro. Wheel suppliers return inches rolled; the gyro returns radians. */
    public static WheelOdometry twoWheels(
            DoubleSupplier forward, DoubleSupplier strafe, DoubleSupplier gyro,
            PodCalibration calibration, Clock clock) {
        return new WheelOdometry(forward, null, strafe, gyro, calibration, clock);
    }

    /**
     * Three wheels.
     *
     * @param gyro only used by the auto-tuner, to measure how far apart the wheels are; may be null
     */
    public static WheelOdometry threeWheels(
            DoubleSupplier left, DoubleSupplier right, DoubleSupplier strafe, DoubleSupplier gyro,
            PodCalibration calibration, Clock clock) {
        return new WheelOdometry(left, right, strafe, gyro, calibration, clock);
    }

    @Override
    public void calibrate(PodCalibration newCalibration) {
        calibration = newCalibration;
        lastTime = Double.NaN;
    }

    @Override
    public void update() {
        double now = clock.seconds();
        PodCalibration c = calibration;
        double f = forward.getAsDouble() * (c.forwardReversed ? -1 : 1);
        double s = strafe.getAsDouble() * (c.strafeReversed ? -1 : 1);
        double r = forwardRight == null ? 0 : forwardRight.getAsDouble() * (c.forwardRightReversed ? -1 : 1);
        double h = forwardRight == null ? gyro.getAsDouble() : 0;
        if (Double.isNaN(lastTime)) {
            lastForward = f;
            lastRight = r;
            lastStrafe = s;
            lastHeading = h;
            lastTime = now;
            return;
        }
        double dt = now - lastTime;
        if (dt < 1e-4) return;

        double df = f - lastForward, ds = s - lastStrafe, dr = r - lastRight;
        double turn, dx;
        if (forwardRight == null) {
            turn = h - lastHeading;
            dx = df + c.forwardLeft * turn;
        } else {
            double width = c.forwardLeft - c.forwardRightLeft;
            turn = Math.abs(width) < 0.5 ? 0 : (dr - df) / width;
            dx = df + c.forwardLeft * turn;
        }
        double dy = ds - c.strafeForward * turn;

        double sinc, cosc;
        if (Math.abs(turn) < 1e-5) {
            sinc = 1 - turn * turn / 6;
            cosc = turn / 2;
        } else {
            sinc = Math.sin(turn) / turn;
            cosc = (1 - Math.cos(turn)) / turn;
        }
        double lx = sinc * dx - cosc * dy, ly = cosc * dx + sinc * dy;
        double cos = Math.cos(heading), sin = Math.sin(heading);
        x += lx * cos - ly * sin;
        y += lx * sin + ly * cos;
        heading += turn;
        velocity = new Twist(dx / dt, dy / dt, turn / dt);

        lastForward = f;
        lastRight = r;
        lastStrafe = s;
        lastHeading = h;
        lastTime = now;
    }

    @Override
    public Pose pose() {
        return new Pose(x, y, heading);
    }

    @Override
    public Twist velocity() {
        return velocity;
    }

    @Override
    public RawPods raw() {
        raw.forward = forward.getAsDouble();
        raw.forwardRight = forwardRight == null ? Double.NaN : forwardRight.getAsDouble();
        raw.strafe = strafe.getAsDouble();
        raw.heading = gyro == null ? Double.NaN : gyro.getAsDouble();
        return raw;
    }
}
