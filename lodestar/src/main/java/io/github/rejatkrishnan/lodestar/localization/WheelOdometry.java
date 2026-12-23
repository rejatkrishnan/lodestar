package io.github.rejatkrishnan.lodestar.localization;

import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import java.util.function.DoubleSupplier;

/**
 * Two or three odometry wheels read straight from encoder ports.
 *
 * <p>With two wheels the heading comes from a gyro. With three it comes from the difference between the
 * two forward wheels, which is fast and never drifts while the robot is still. A gyro then takes out what
 * the wheels get wrong by slipping, see {@link HeadingFilter}.
 *
 * <p>Between readings the robot is assumed to drive a circular arc, which is exact when its velocity is
 * steady, rather than a straight line.
 */
public final class WheelOdometry implements Odometry {
    private final DoubleSupplier forward, forwardRight, strafe, gyro;
    private final Clock clock;
    private final RawPods raw = new RawPods();
    private PodCalibration calibration;

    /** Quicker than any robot, in inches and radians per second. */
    private static final double FASTEST = 120, FASTEST_TURN = 15;

    private double lastForward, lastRight, lastStrafe, lastHeading;
    private double x, y, heading;
    private Pose pose = new Pose(0, 0, 0);

    // Three wheels with a gyro
    private final HeadingFilter filter;
    private double wrong; // what the wheels have counted too much. The heading no longer has it in it
    private double askedX, askedY; // where the robot was when that was found out
    private double otherX, otherY; // how much further it would be if the other forward wheel were the wrong one
    private int wrongSide, mistakes;

    private double lastTime = Double.NaN;
    private Twist velocity = Twist.ZERO;
    private final JumpCheck check = new JumpCheck();
    private boolean failed;
    private double silentSince = Double.NaN; // since when the gyro of two wheels has not answered

    private WheelOdometry(
            DoubleSupplier forward, DoubleSupplier forwardRight, DoubleSupplier strafe,
            DoubleSupplier gyro, PodCalibration calibration, Clock clock) {
        this.forward = forward;
        this.forwardRight = forwardRight;
        this.strafe = strafe;
        this.gyro = gyro;
        this.calibration = calibration;
        this.clock = clock;
        filter = forwardRight == null || gyro == null ? null : new HeadingFilter();
    }

    /**
     * Two wheels and a gyro. Wheel suppliers return inches rolled. The gyro returns radians, or NaN when it cannot
     * be read.
     */
    public static WheelOdometry twoWheels(
            DoubleSupplier forward, DoubleSupplier strafe, DoubleSupplier gyro,
            PodCalibration calibration, Clock clock) {
        return new WheelOdometry(forward, null, strafe, gyro, calibration, clock);
    }

    /**
     * Three wheels.
     *
     * @param gyro takes out what the wheels get wrong when they slip, and tells the auto-tuner how far apart they are.
     *     It is only asked now and then, because that takes time. It may be null, and says NaN when it cannot be read.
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
        if (filter != null) filter.restart();
    }

    @Override
    public void update() {
        double now = clock.seconds();
        PodCalibration c = calibration;
        double rolledForward = forward.getAsDouble(), rolledLeft = strafe.getAsDouble();
        double f = rolledForward * (c.forwardReversed ? -1 : 1);
        double s = rolledLeft * (c.strafeReversed ? -1 : 1);
        double r = forwardRight == null ? 0 : forwardRight.getAsDouble() * (c.forwardRightReversed ? -1 : 1);
        double h = forwardRight == null ? gyro.getAsDouble() : 0;
        if (!Double.isNaN(h)) silentSince = Double.NaN;
        else if (Double.isNaN(silentSince)) silentSince = now;
        if (Double.isNaN(lastTime)) {
            failed = Double.isNaN(f + r + s + h);
            if (failed) return;
            remember(f, r, s, h, now);
            setRaw(rolledForward, rolledLeft, h);
            return;
        }
        double dt = now - lastTime;
        if (dt < 1e-4) return;
        // When a hub cannot be read, every wheel suddenly says zero.
        boolean nothing = f == 0 && r == 0 && s == 0
                && Math.abs(lastForward) + Math.abs(lastRight) + Math.abs(lastStrafe) > 0.1;
        failed = nothing || Double.isNaN(f + r + s + h);
        if (failed) {
            check.nothing();
            return;
        }
        JumpCheck.Step step =
                check.judge(now, lastTime, f - lastForward, r - lastRight, s - lastStrafe, h - lastHeading);
        failed = step == JumpCheck.Step.WRONG;
        if (failed) return;
        setRaw(rolledForward, rolledLeft, h);
        if (step == JumpCheck.Step.RESTARTED) {
            if (filter != null) filter.wheelsMissed();
            remember(f, r, s, h, now);
            return;
        }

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
        remember(f, r, s, h, now);
        if (filter == null) {
            pose = new Pose(x, y, heading);
            return;
        }
        if (Math.abs(c.forwardLeft - c.forwardRightLeft) >= 0.5) correct(now, dt, df, dr, turn);
        // A correction can be a jump. The robot then catches up with it no faster than a robot can move.
        double most = 0.5 + FASTEST * dt, mostTurn = 0.05 + FASTEST_TURN * dt;
        double farX = x - pose.x, farY = y - pose.y, far = Math.hypot(farX, farY), part = far > most ? most / far : 1;
        double more = Math.max(-mostTurn, Math.min(mostTurn, heading - pose.heading));
        pose = new Pose(pose.x + part * farX, pose.y + part * farY, pose.heading + more);
    }

    /** Lets the gyro take out what the wheels have counted too much. */
    private void correct(double now, double dt, double left, double right, double turn) {
        PodCalibration c = calibration;
        filter.roll(now, dt, left, right, turn, c.forwardLeft - c.forwardRightLeft);
        if (filter.isDue(now)) askGyro(now);
        double madeUp = filter.madeUpRate();
        if (madeUp == 0) return;
        velocity = new Twist(velocity.vx - rollingWheel() * madeUp, velocity.vy + c.strafeForward * madeUp,
                velocity.omega - madeUp);
    }

    private void askGyro(double now) {
        double before = wrong;
        wrong = filter.ask(now, heading + wrong, gyro.getAsDouble());
        double madeUp = wrong - before;
        heading -= madeUp;
        // The heading went wrong little by little on the way here, so the way is turned by half of it.
        double cos = Math.cos(madeUp / 2), sin = Math.sin(madeUp / 2), dx = x - askedX, dy = y - askedY;
        // A turn that is not real also moves the position, because the wheels are not in the middle of the robot.
        double ahead = -rollingWheel() * madeUp, left = calibration.strafeForward * madeUp;
        double c = Math.cos(heading), s = Math.sin(heading);
        x = askedX + dx * cos + dy * sin + ahead * c - left * s;
        y = askedY - dx * sin + dy * cos + ahead * s + left * c;

        int side = filter.wrongSide();
        if (filter.mistakes() != mistakes) {
            otherX = otherY = 0;
        } else if (side * wrongSide < 0) {
            // It was the other wheel after all.
            x += wrongSide * otherX;
            y += wrongSide * otherY;
        }
        mistakes = filter.mistakes();
        wrongSide = side;
        double other = (calibration.forwardLeft - calibration.forwardRightLeft) * madeUp;
        otherX += other * c;
        otherY += other * s;
        askedX = x;
        askedY = y;
    }

    /** Where the forward wheel is that can be trusted. If nobody knows which one is wrong, both are to blame. */
    private double rollingWheel() {
        int wrongSide = filter.wrongSide();
        return wrongSide < 0 ? calibration.forwardRightLeft : wrongSide > 0 ? calibration.forwardLeft
                : (calibration.forwardLeft + calibration.forwardRightLeft) / 2;
    }

    private void remember(double f, double r, double s, double h, double now) {
        lastForward = f;
        lastRight = r;
        lastStrafe = s;
        lastHeading = h;
        lastTime = now;
    }

    @Override
    public boolean readFailed() {
        return failed;
    }

    @Override
    public String problem() {
        if (clock.seconds() - silentSince > 0.2) {
            return "The Control Hub's gyro stopped answering, perhaps because of static electricity. Press INIT again. If"
                    + " that does not help, restart the robot.";
        }
        int side = filter == null ? 0 : filter.failedSide();
        return side == 0 ? null : "The " + (side < 0 ? "left" : "right") + " odometry wheel did not roll. Lodestar goes on"
                + " with the other two and the gyro. Check that wheel and its cable.";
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
    public boolean needsSteadyGyro() {
        return forwardRight == null;
    }

    private void setRaw(double rolledForward, double rolledLeft, double turned) {
        raw.forward = rolledForward;
        raw.strafe = rolledLeft;
        if (!Double.isNaN(turned)) raw.heading = turned;
    }

    @Override
    public RawPods raw() {
        // With two wheels the gyro is read on every loop anyway, and asking it again would take time.
        if (forwardRight == null) return raw;
        setRaw(forward.getAsDouble(), strafe.getAsDouble(), gyro == null ? 0 : gyro.getAsDouble());
        raw.forwardRight = forwardRight.getAsDouble();
        if (gyro == null) raw.heading = Double.NaN;
        return raw;
    }
}
