package io.github.rejatkrishnan.lodestar.localization;

import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.hardware.Encoder;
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
    private final Encoder forward, forwardRight, strafe;
    private final DoubleSupplier gyro;
    private final Clock clock;
    private final RawPods raw = new RawPods();
    private PodCalibration calibration;

    /** Quicker than any robot, in inches and radians per second. */
    private static final double FASTEST = 120, FASTEST_TURN = 15;

    private double lastForward, lastRight, lastStrafe, lastHeading;
    private double x, y, heading;
    private Pose pose = new Pose(0, 0, 0);

    // What the robot did in one step, seen from where it was: how far it rolled, how it turned, and where that led
    private double dx, dy, turn, ahead, left;
    private Pose movedMeanwhile;

    // Three wheels with a gyro
    private final HeadingFilter filter;
    private double wrong; // what the wheels have counted too much. The heading no longer has it in it
    private double askedX, askedY; // where the robot was at the gyro's last answer
    private double lastOff, bentX, bentY, spunX, spunY; // what that answer said, too, but was not certain yet
    private double otherX, otherY; // how much further it would be if the other forward wheel were the wrong one
    private int wrongSide, mistakes;

    private double lastTime = Double.NaN;
    private final ReadTime time = new ReadTime();
    private final Speedometer speedometer = new Speedometer();
    private Twist velocity = Twist.ZERO;
    private final Speedometer wheels; // how fast three wheels say it is, without the gyro
    private Twist unchecked = Twist.ZERO;
    private final JumpCheck check = new JumpCheck();
    private boolean failed;
    private int restarts; // how often the hubs of its encoders were without power
    private Twist unseen;

    /**
     * After so many seconds without a reading, nobody knows any more on which way the robot has got to where it is. That only matters if it
     * has gone further than so many inches.
     */
    private static final double GAP = 0.15, FAR = 1;

    /** So many radians can the gyro of two wheels turn in between if it has not begun anew, and so many more in each second. */
    private static final double TURNS = 0.1, TURNS_IN_A_SECOND = 20;

    private double silentSince = Double.NaN; // since when the gyro of two wheels has not answered

    /** Somebody else has read the wheels for this one, and may be wrong by so many seconds about when that was. */
    double unsure;

    private WheelOdometry(
            DoubleSupplier forward, DoubleSupplier forwardRight, DoubleSupplier strafe,
            DoubleSupplier gyro, PodCalibration calibration, Clock clock) {
        this.forward = Encoder.of(forward);
        this.forwardRight = Encoder.of(forwardRight);
        this.strafe = Encoder.of(strafe);
        this.gyro = gyro;
        this.calibration = calibration;
        this.clock = clock;
        filter = forwardRight == null || gyro == null ? null : new HeadingFilter();
        wheels = filter == null ? null : new Speedometer();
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
        unseen = null;
        double asked = clock.seconds();
        PodCalibration c = calibration;
        double rolledForward = forward.getAsDouble(), rolledLeft = strafe.getAsDouble();
        double f = rolledForward * (c.forwardReversed ? -1 : 1);
        double s = rolledLeft * (c.strafeReversed ? -1 : 1);
        double r = forwardRight == null ? 0 : forwardRight.getAsDouble() * (c.forwardRightReversed ? -1 : 1);
        time.read(asked, clock.seconds());
        double now = time.at();
        double h = forwardRight == null ? gyro.getAsDouble() : 0;
        if (!Double.isNaN(h)) silentSince = Double.NaN;
        else if (Double.isNaN(silentSince)) silentSince = now;
        int restartsNow = restartsNow();
        boolean anew = restartsNow != restarts;
        if (Double.isNaN(lastTime)) {
            failed = Double.isNaN(f + r + s + h);
            if (failed) return;
            restarts = restartsNow;
            remember(f, r, s, h, now);
            startAt(now);
            setRaw(rolledForward, rolledLeft, h);
            return;
        }
        double dt = now - lastTime;
        if (dt < 1e-4) return;
        // When a hub cannot be read, every wheel suddenly says zero.
        boolean nothing = !anew && f == 0 && r == 0 && s == 0
                && Math.abs(lastForward) + Math.abs(lastRight) + Math.abs(lastStrafe) > 0.1;
        failed = nothing || Double.isNaN(f + r + s + h);
        if (failed) {
            check.nothing();
            return;
        }
        JumpCheck.Step step = anew ? JumpCheck.Step.RESTARTED
                : check.judge(now, lastTime, f - lastForward, r - lastRight, s - lastStrafe, h - lastHeading);
        failed = step == JumpCheck.Step.WRONG;
        if (failed) return;
        setRaw(rolledForward, rolledLeft, h);
        if (step == JumpCheck.Step.RESTARTED) {
            restarts = restartsNow;
            startAgain(f, r, s, h, now, dt);
            return;
        }

        double df = f - lastForward, dr = r - lastRight;
        step(df, dr, s - lastStrafe, h - lastHeading);
        if (dt > GAP && Math.abs(dx) + Math.abs(dy) > FAR) unseen = new Twist(dx, dy, turn);
        double cos = Math.cos(heading), sin = Math.sin(heading);
        x += ahead * cos - left * sin;
        y += ahead * sin + left * cos;
        heading += turn;
        remember(f, r, s, h, now);
        double unsureNow = time.unsure() + unsure;
        if (wheels != null) unchecked = wheels.moved(now, unsureNow, dx, dy, turn);
        if (filter != null && Math.abs(c.forwardLeft - c.forwardRightLeft) >= 0.5) correct(now, dt, df, dr);
        velocity = speedometer.moved(now, unsureNow, dx, dy, turn);
        if (unseen != null) startAt(now); // that was only how fast it went on average
        if (filter == null) {
            pose = new Pose(x, y, heading);
            return;
        }
        // A correction can be a jump. The robot then catches up with it no faster than a robot can move.
        double most = 0.5 + FASTEST * dt, mostTurn = 0.05 + FASTEST_TURN * dt;
        double farX = x - pose.x, farY = y - pose.y, far = Math.hypot(farX, farY), part = far > most ? most / far : 1;
        double more = Math.max(-mostTurn, Math.min(mostTurn, heading - pose.heading));
        pose = new Pose(pose.x + part * farX, pose.y + part * farY, pose.heading + more);
    }

    /** The wheels count from somewhere else now. So nobody knows how far they have rolled since the last reading, but the gyro has gone on. */
    private void startAgain(double f, double r, double s, double h, double now, double seconds) {
        check.nothing();
        double before = heading;
        boolean known = false;
        if (forwardRight == null) {
            known = Math.abs(h - lastHeading) < TURNS + TURNS_IN_A_SECOND * seconds;
            if (known) heading += h - lastHeading;
        } else if (filter != null) {
            double wasX = x, wasY = y;
            filter.wheelsMissed(seconds);
            askGyro(now);
            known = !Double.isNaN(filter.off());
            // It has only turned meanwhile. All that it did before was right.
            x = askedX = wasX;
            y = askedY = wasY;
            lastOff = bentX = bentY = spunX = spunY = otherX = otherY = 0;
        }
        unseen = new Twist(Double.NaN, Double.NaN, known ? heading - before : Double.NaN);
        remember(f, r, s, h, now);
        startAt(now);
        pose = new Pose(x, y, heading);
    }

    /** Works out what the robot did while its wheels rolled this far and its gyro turned by this much. */
    private void step(double df, double dr, double ds, double dh) {
        PodCalibration c = calibration;
        double width = c.forwardLeft - c.forwardRightLeft;
        turn = forwardRight == null ? dh : Math.abs(width) < 0.5 ? 0 : (dr - df) / width;
        dx = df + c.forwardLeft * turn;
        dy = ds - c.strafeForward * turn;
        double sinc, cosc;
        if (Math.abs(turn) < 1e-5) {
            sinc = 1 - turn * turn / 6;
            cosc = turn / 2;
        } else {
            sinc = Math.sin(turn) / turn;
            cosc = (1 - Math.cos(turn)) / turn;
        }
        ahead = sinc * dx - cosc * dy;
        left = cosc * dx + sinc * dy;
    }

    /**
     * How far the robot has moved since the last {@link #update} that got a good reading, seen from where it was then. That can be long ago,
     * because a hub counts on while no OpMode runs. Null if nobody can know it.
     */
    public Pose movedSince() {
        if (Double.isNaN(lastTime) || filter != null && filter.failedSide() != 0) return null;
        forward.readAgain();
        strafe.readAgain();
        if (forwardRight != null) forwardRight.readAgain();
        PodCalibration c = calibration;
        double f = forward.getAsDouble() * (c.forwardReversed ? -1 : 1);
        double s = strafe.getAsDouble() * (c.strafeReversed ? -1 : 1);
        double r = forwardRight == null ? 0 : forwardRight.getAsDouble() * (c.forwardRightReversed ? -1 : 1);
        double h = forwardRight == null ? gyro.getAsDouble() : 0;
        if (restartsNow() != restarts || startsOver(f, lastForward) || startsOver(r, lastRight) || startsOver(s, lastStrafe)) return null;
        step(f - lastForward, r - lastRight, s - lastStrafe, h - lastHeading);
        return Double.isNaN(ahead + left + turn) ? null : new Pose(ahead, left, turn);
    }

    private int restartsNow() {
        return forward.restarts() + strafe.restarts() + (forwardRight == null ? 0 : forwardRight.restarts());
    }

    /** True if somebody has set this count to zero since, or the hub was without power. */
    private static boolean startsOver(double now, double before) {
        return Math.abs(now) < 0.02 && Math.abs(before) > 0.2;
    }

    /** @param moved what {@link #movedSince} said of the same wheels in the last OpMode, or null */
    public WheelOdometry after(Pose moved) {
        movedMeanwhile = moved;
        return this;
    }

    @Override
    public Pose movedMeanwhile() {
        return movedMeanwhile;
    }

    /** Lets the gyro take out what the wheels have counted too much, now and before. */
    private void correct(double now, double dt, double rolledLeft, double rolledRight) {
        PodCalibration c = calibration;
        filter.roll(now, dt, rolledLeft, rolledRight, turn, c.forwardLeft - c.forwardRightLeft);
        if (filter.isDue(now)) askGyro(now);
        double madeUp = filter.madeUpRate() * dt;
        if (madeUp == 0) return;
        dx -= rollingWheel() * madeUp;
        dy += c.strafeForward * madeUp;
        turn -= madeUp;
    }

    private void askGyro(double now) {
        double before = wrong;
        wrong = filter.ask(now, heading + wrong, gyro.getAsDouble());
        double off = filter.off();
        if (Double.isNaN(off)) return;
        // The heading went wrong little by little, so each part of the way is turned by what it was wrong in the middle.
        double middle = (lastOff + off) / 2, cos = Math.cos(middle), sin = Math.sin(middle);
        double wayX = x - askedX, wayY = y - askedY;
        bentX += wayX * cos + wayY * sin - wayX;
        bentY += wayY * cos - wayX * sin - wayY;
        // A turn that is not real also moves the position, because the wheels are not in the middle of the robot.
        spunX += (off - lastOff) * Math.cos(heading - off);
        spunY += (off - lastOff) * Math.sin(heading - off);
        double madeUp = wrong - before, part = off == 0 ? 0 : madeUp / off; // how much of that is certain
        double tooFar = -rollingWheel(), tooLeft = calibration.strafeForward;
        x += part * (bentX + tooFar * spunX - tooLeft * spunY);
        y += part * (bentY + tooFar * spunY + tooLeft * spunX);
        heading -= madeUp;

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
        double other = (calibration.forwardLeft - calibration.forwardRightLeft) * part;
        otherX += other * spunX;
        otherY += other * spunY;
        askedX = x;
        askedY = y;
        // The rest may turn out to be true at the next answer.
        double rest = filter.fits() ? 0 : 1 - part;
        lastOff = rest * off;
        bentX *= rest;
        bentY *= rest;
        spunX *= rest;
        spunY *= rest;
    }

    /** Where the forward wheel is that can be trusted. If nobody knows which one is wrong, both are to blame. */
    private double rollingWheel() {
        int wrongSide = filter.wrongSide();
        return wrongSide < 0 ? calibration.forwardRightLeft : wrongSide > 0 ? calibration.forwardLeft
                : (calibration.forwardLeft + calibration.forwardRightLeft) / 2;
    }

    private void startAt(double now) {
        speedometer.start(now);
        if (wheels != null) wheels.start(now);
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
    public Twist unseen() {
        return unseen;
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
    public Twist unchecked() {
        return wheels == null ? velocity : unchecked;
    }

    @Override
    public double blur() {
        return speedometer.blur();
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
