package io.github.rejatkrishnan.lodestar.tuning;

import io.github.rejatkrishnan.lodestar.Lodestar;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.control.BatteryModel;
import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.control.DriveModel;
import io.github.rejatkrishnan.lodestar.control.Drivetrain;
import io.github.rejatkrishnan.lodestar.control.MotionObserver;
import io.github.rejatkrishnan.lodestar.control.MotorDriver;
import io.github.rejatkrishnan.lodestar.control.PathFollower;
import io.github.rejatkrishnan.lodestar.control.Tuning;
import io.github.rejatkrishnan.lodestar.control.WheelSolver;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.hardware.Csv;
import io.github.rejatkrishnan.lodestar.hardware.Level;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.localization.Odometry;
import io.github.rejatkrishnan.lodestar.localization.PodCalibration;
import io.github.rejatkrishnan.lodestar.localization.WheelOdometry;
import io.github.rejatkrishnan.lodestar.path.Path;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Measures everything the controller needs to know about a robot, by driving it for about 45 seconds.
 *
 * <ol>
 *   <li>Turns each wheel alone and watches the gyro, to learn which motors are reversed.
 *   <li>Drives forward and left, to learn which way the odometry wheels count.
 *   <li>Spins both ways, to learn where the odometry wheels are.
 *   <li>Drives and turns at several powers, to learn how voltage becomes speed and acceleration, how
 *       much grip there is and how long a command takes to act.
 *   <li>Drives a short path with the new numbers, to check them.
 * </ol>
 *
 * <p>A tall robot can lift its wheels in the fast runs. This notices it from the hub's gyro, lets go at once, and
 * repeats the run more gently until all the wheels stay down. The limit found that way is part of the result.
 *
 * <p>A strip 3 tiles long and 2 tiles wide is enough, if the robot starts in the middle of it and looks along it. To measure how it
 * slides to the side, the robot turns first, so that it slides along the strip, too. The "Lodestar 1: Auto Tune" OpMode runs this on
 * a robot, and the simulator runs the same code.
 */
public final class AutoTuner {
    private static final double BACK_UP = 18; // inches behind the start that a test run begins
    private static final double ROOM = 38; // inches a test run may use, including braking
    private static final double EDGE = 23; // inches from the start where every test run ends
    private static final double SIDE = 9; // inches to the side of the start where every test run ends
    private static final double ASTRAY = 6; // inches to the side of the start where no test run begins
    private static final double SIDEWAYS = -Math.PI / 2; // to slide left along the strip, the robot faces this way
    private static final double MOST_SLANT = Math.toRadians(10); // a test run goes this far off the strip's direction
    private static final double TEST_FROM_X = -18, TEST_FROM_Y = -8; // where the test path begins
    private static final double[] LEVELS = {0.30, 0.55, 1.0};
    private static final double WORST_FIT = 2.5; // volts
    // How far the robot leans, in degrees. With all its wheels on the floor it is less than 3.
    private static final double LIFTED = 3, DOWN = 1.5, TIPPED = 45;
    private static final double SPARE = 1.15; // the test runs push this much harder than Lodestar will later
    private static final String[] WHEELS = {"front left", "front right", "back left", "back right"};

    private final LodestarRobot robot;
    private final RobotHardware hardware;
    private final Odometry odometry;
    private final Drivetrain wheels;
    private final Clock clock;
    private final Level level;

    private final List<Step> steps = new ArrayList<>();
    private int index = -1;
    private Step step;
    private double stepStarted;
    private String problem;
    private boolean finished;

    // Results so far.
    private final boolean[] motorReversed = new boolean[4];
    private boolean forwardReversed, rightReversed, strafeReversed;
    private double forwardLeft, rightLeft, strafeForward;
    private DriveModel model;
    private RobotCalibration result;
    private double fitError, testError, testEnd;
    private double hardestPush; // the hardest push a test run may make, in in/s^2
    private int lifts; // how often the wheels left the floor
    private boolean held; // that limit kept a test run from going all out
    private final List<String> notes = new ArrayList<>();

    // Latest readings, with the pod directions found so far applied.
    private double now, dt, volts, f, r, l, h;
    private double[] toWheels = new double[4]; // the powers sent last, as if none of the wheels were reversed
    private double sentAt; // when the wheels got them. That takes a hub some milliseconds, one wheel after the other
    private boolean twoForward;
    private double headingGoal;
    private double lean; // in degrees
    private boolean watching;

    // Where the robot is, measured from where tuning began. The readings are kept until the odometry
    // wheels have been located, and then played through it from the beginning.
    private WheelOdometry tracker;
    private double trackTime;
    private final List<double[]> history = new ArrayList<>();

    private final Log[] logs = {new Log(), new Log(), new Log()}; // forward, left, turn

    /** @param robot a robot that has been connected, so its hardware is ready */
    public AutoTuner(LodestarRobot robot) {
        this.robot = robot;
        hardware = robot.hardware();
        odometry = robot.drive.odometry();
        if (odometry.raw() == null) {
            throw new IllegalStateException("This kind of odometry cannot be tuned automatically.");
        }
        // Start from zero, so that the readings below are exactly what the encoders count.
        odometry.calibrate(PodCalibration.none());
        twoForward = !Double.isNaN(odometry.raw().forwardRight);
        clock = hardware.clock();
        wheels = hardware.drivetrain(robot.motorNames(), new boolean[4]);
        hardware.readVoltageOften(true);
        level = hardware.level();
        robot.tuning().staysDownUpTo(Double.POSITIVE_INFINITY); // that is measured again
        hardestPush = robot.tuning().hardestPush();
        now = clock.seconds();

        steps.add(new Rest("Checking the gyro", 0.6, this::checkStill));
        for (int i = 0; i < 4; i++) steps.add(new Pulse(i));
        steps.add(new Direction(true));
        steps.add(new Direction(false));
        steps.add(new Spin());
        steps.add(new GoTo(-BACK_UP, 0, 0));
        for (double level : LEVELS) {
            for (int way = 1; way >= -1; way -= 2) steps.add(new Run(0, level * way, false));
        }
        steps.add(new GoTo(-BACK_UP, 0, SIDEWAYS));
        for (double level : LEVELS) {
            for (int way = 1; way >= -1; way -= 2) steps.add(new Run(1, level * way, false));
        }
        steps.add(new GoTo(0, 0, SIDEWAYS));
        for (double level : LEVELS) {
            for (int way = 1; way >= -1; way -= 2) steps.add(new Run(2, level * way, false));
        }
        steps.add(new Rest("Working out the numbers", 0.1, this::solve));
        steps.add(new GoTo(TEST_FROM_X, TEST_FROM_Y, 0));
        steps.add(new TestPath());
    }

    /** Runs one loop. Returns true when tuning has finished or failed. */
    public boolean step() {
        if (finished) return true;
        hardware.beginLoop();
        odometry.update();
        if (odometry.readFailed()) {
            // Nothing new to learn from. The motors go on as they were, but not for long.
            if (clock.seconds() - now < PathFollower.BLIND_AFTER) return false;
            fail("The odometry stopped sending readings. Check its cables and tune again.");
            stop();
            return true;
        }
        read();
        if (index < 0) next();
        boolean done = step.run();
        if (problem != null) {
            stop();
            return true;
        }
        if (done) {
            if (index == steps.size() - 1) stop();
            else next();
        }
        return finished;
    }

    /** Stops the wheels, finished or not. */
    public void stop() {
        wheels.setPowers(0, 0, 0, 0);
        hardware.readVoltageOften(false);
        if (!finished && logs[0].n > 0 && hardware.logs() != null) hardware.logs().save("tune", "", this::writeTo);
        finished = true;
    }

    /** The raw measurements, for anyone who wants to look at them later. */
    private void writeTo(Appendable out) throws IOException {
        String[] names = {"forward", "left", "turn"};
        StringBuilder b = new StringBuilder("test,run,seconds,power,volts,position,lean,forwardSpeed,leftSpeed,turnSpeed,"
                + "frontLeft,frontRight,backLeft,backRight,sentAt,Lodestar " + Lodestar.VERSION + "\n");
        for (int a = 0; a < 3; a++) {
            Log d = logs[a];
            for (int run = 0; run < d.starts.size(); run++) {
                for (int i = d.starts.get(run); i < d.end(run); i++) {
                    b.append(names[a]).append(',').append(run);
                    for (double v : new double[] {d.t[i] - logs[0].t[0], d.u[i], d.v[i], d.x[i], d.lean[i], d.speed[0][i],
                            d.speed[1][i], Math.toDegrees(d.speed[2][i]), d.wheels[0][i], d.wheels[1][i], d.wheels[2][i],
                            d.wheels[3][i], d.at[i] - logs[0].t[0]}) {
                        b.append(',');
                        Csv.number(b, v);
                    }
                    out.append(b.append(",\n"));
                    b.setLength(0);
                }
            }
        }
    }

    private void next() {
        step = steps.get(++index);
        restartClock();
        step.begin();
    }

    /** Working out the numbers and restarting the Pinpoint take a while. The next step starts after that. */
    private void restartClock() {
        now = clock.seconds();
        stepStarted = now;
    }

    private void read() {
        double t = clock.seconds();
        dt = t - now;
        now = t;
        volts = wheels.voltage();
        Odometry.RawPods raw = odometry.raw();
        f = raw.forward * (forwardReversed ? -1 : 1);
        r = twoForward ? raw.forwardRight * (rightReversed ? -1 : 1) : 0;
        l = raw.strafe * (strafeReversed ? -1 : 1);
        h = raw.heading;
        if (watching) lean = level.lean();
        if (lean > TIPPED) {
            fail("The robot tipped over. Move its heavy parts lower, or set tuning().maxAcceleration = 100 in Robot.java,"
                    + " and tune again.");
        }
        trackTime = now;
        if (tracker != null) tracker.update();
        else history.add(new double[] {now, raw.forward, raw.strafe, raw.heading});
    }

    private void startTracking() {
        tracker = WheelOdometry.twoWheels(() -> f, () -> l, () -> h,
                new PodCalibration(forwardLeft, 0, strafeForward, false, false, false), () -> trackTime);
        for (double[] past : history) {
            trackTime = past[0];
            f = past[1] * (forwardReversed ? -1 : 1);
            l = past[2] * (strafeReversed ? -1 : 1);
            h = past[3];
            tracker.update();
        }
        history.clear();
    }

    /** Sends powers in robot terms: forward, left, counter-clockwise. */
    private void drive(double forward, double left, double turn) {
        double[] p = {forward - left - turn, forward + left + turn, forward + left - turn, forward - left + turn};
        double max = 1;
        for (double v : p) max = Math.max(max, Math.abs(v));
        for (int i = 0; i < 4; i++) p[i] /= max;
        send(p);
    }

    private void fail(String message) {
        problem = message;
    }

    private static double within(double most, double value) {
        return Math.max(-most, Math.min(most, value));
    }

    /** Starts to watch how far the robot leans. It has to stand still now. */
    private void watch(boolean on) {
        watching = on && level != null;
        lean = 0;
        if (watching) level.reset();
    }

    /** The wheels left the floor. From now on every test run is gentler. */
    private void wheelsLifted(double push) {
        lifts++;
        hardestPush = Math.max(50, Math.min(0.65 * push, 0.8 * hardestPush));
        if (lifts > 6) {
            fail("The robot lifts its wheels even when it is pushed gently. Move its heavy parts lower, or put weight on"
                    + " the side that lifts, and tune again.");
        }
    }

    /** The hardest push that keeps all the wheels down, with some to spare. Infinite if they never lifted. */
    private double staysDownUpTo() {
        return lifts == 0 ? Double.POSITIVE_INFINITY : hardestPush / SPARE;
    }

    // ---- Steps ---------------------------------------------------------------------------------------

    private abstract class Step {
        final String label;

        Step(String label) {
            this.label = label;
        }

        void begin() {}

        abstract boolean run();

        double elapsed() {
            return now - stepStarted;
        }
    }

    private final class Rest extends Step {
        final double seconds;
        final Runnable after;

        Rest(String label, double seconds, Runnable after) {
            super(label);
            this.seconds = seconds;
            this.after = after;
        }

        @Override
        void begin() {
            wheels.setPowers(0, 0, 0, 0);
            headingGoal = h;
        }

        @Override
        boolean run() {
            if (elapsed() < seconds) return false;
            after.run();
            return true;
        }
    }

    private void checkStill() {
        if (Double.isNaN(h) || Double.isNaN(f) || Double.isNaN(l)) {
            fail("The odometry is not sending readings. Check its cable and its name in the configuration.");
        } else if (Math.abs(h - headingGoal) > Math.toRadians(1.5)) {
            fail("The heading is changing while the robot sits still. Keep it still and press INIT again.");
        } else if (volts < 11.5) {
            notes.add(String.format(Locale.US,
                    "The battery is at %.1f V. Tuning works best on a full one.", volts));
        }
    }

    /** Turns one wheel a little, and back. The way the robot twists says which way the motor went. */
    private final class Pulse extends Step {
        final int wheel;
        double startHeading, power, way, backSince;

        Pulse(int wheel) {
            super("Turning the " + WHEELS[wheel] + " wheel");
            this.wheel = wheel;
        }

        @Override
        void begin() {
            startHeading = h;
            power = 0;
            way = 0;
        }

        @Override
        boolean run() {
            double turned = h - startHeading;
            if (way == 0) {
                // Push harder until the robot clearly moves, so this works on light and heavy robots.
                if (elapsed() < 1.2 && Math.abs(turned) < Math.toRadians(5)) {
                    power = Math.min(1, 0.35 + elapsed() * 0.6);
                    push(power);
                    return false;
                }
                if (Math.abs(turned) < Math.toRadians(1.5)) {
                    fail("The " + WHEELS[wheel] + " motor (\"" + robot.motorNames()[wheel]
                            + "\") did not move the robot. Check its cable and its name in the configuration.");
                    return true;
                }
                boolean leftSide = wheel == 0 || wheel == 2;
                // A left wheel driving forward turns the robot clockwise, and a right one the other way.
                motorReversed[wheel] = (turned > 0) == leftSide;
                way = Math.signum(turned);
                backSince = now;
            }
            // Back again, so that the robot stays where it was put.
            if (Double.isNaN(quietAt) && turned * way > Math.toRadians(2) && now - backSince < 0.6) {
                push(-power);
                return false;
            }
            wheels.setPowers(0, 0, 0, 0);
            stillSince(0.25);
            return quiet();
        }

        private void push(double power) {
            double[] p = new double[4];
            p[wheel] = power;
            wheels.setPowers(p[0], p[1], p[2], p[3]);
        }
    }

    private double quietAt = Double.NaN;

    private void stillSince(double seconds) {
        if (Double.isNaN(quietAt)) quietAt = now + seconds;
    }

    private boolean quiet() {
        if (now < quietAt) return false;
        quietAt = Double.NaN;
        return true;
    }

    /** Drives a little way forward or left, and back, to see which way the odometry wheels count. */
    private final class Direction extends Step {
        final boolean forward;
        double f0, r0, l0, backSince;
        boolean decided;

        Direction(boolean forward) {
            super(forward ? "Driving FORWARD a little" : "Sliding LEFT a little");
            this.forward = forward;
        }

        @Override
        void begin() {
            f0 = f;
            r0 = r;
            l0 = l;
            headingGoal = h;
            decided = false;
        }

        @Override
        boolean run() {
            double df = f - f0, dr = r - r0, dl = l - l0;
            if (decided) {
                double back = now - backSince;
                if (back < 0) return false;
                if (Double.isNaN(quietAt) && (forward ? df : dl) > 1.5 && back < 1) {
                    push(-gently(back));
                    return false;
                }
                wheels.setPowers(0, 0, 0, 0);
                stillSince(0.25);
                return quiet();
            }
            double moved = Math.abs(forward ? df : dl);
            if (elapsed() < 1.5 && moved < 3) {
                push(gently(elapsed()));
                return false;
            }
            wheels.setPowers(0, 0, 0, 0);
            if (Math.abs(h - headingGoal) > Math.toRadians(22)) {
                fail("The robot spun instead of driving " + (forward ? "forward" : "left")
                        + ". Two drive motors have each other's names. Check the four motor names in Robot.java.");
                return true;
            }
            if (moved < 1.5) {
                fail(forward
                        ? "The forward odometry wheel did not turn when the robot drove forward. Check that it"
                                + " touches the floor, that its cable is in, and that the forward and strafe"
                                + " wheels are not swapped. If the robot did not drive forward, two drive"
                                + " motors have each other's names."
                        : "The strafe odometry wheel did not turn when the robot slid left. Check that it touches"
                                + " the floor and that its cable is in. If the robot did not slide, two drive"
                                + " motors have each other's names.");
                return true;
            }
            // From now on the readings have their new signs, so the ones from the start need them, too.
            if (forward) {
                forwardReversed ^= df < 0;
                if (df < 0) f0 = -f0;
                if (twoForward) {
                    if (Math.abs(dr) < 1.5) {
                        fail("The right odometry wheel did not turn. Check its cable and that it touches the floor.");
                        return true;
                    }
                    rightReversed ^= dr < 0;
                }
            } else {
                strafeReversed ^= dl < 0;
                if (dl < 0) l0 = -l0;
            }
            decided = true;
            backSince = now + 0.2; // it comes to rest first, or the wheels of a tall robot could lift
            return false;
        }

        private double gently(double since) {
            return Math.min(0.5, 0.25 + 0.3 * since);
        }

        private void push(double power) {
            drive(forward ? power : 0, forward ? 0 : power, within(0.25, 1.2 * (headingGoal - h)));
        }
    }

    /** Spins one way and back. How far each odometry wheel rolls says how far it is from the center. */
    private final class Spin extends Step {
        double h0, turnTo, before, rate, push;
        int stage;
        // Sums for fitting inches rolled against radians turned.
        double lastF, lastR, lastL, lastH;
        double hh, hf, hr, hl;

        Spin() {
            super("Spinning to find the odometry wheels");
        }

        @Override
        void begin() {
            h0 = h;
            stage = 0;
            turnTo = h0 + 2 * 2 * Math.PI;
            before = h;
            rate = 0;
            push = 0.2;
            mark();
        }

        private void mark() {
            lastF = f;
            lastR = r;
            lastL = l;
            lastH = h;
        }

        @Override
        boolean run() {
            if (elapsed() > 25) {
                fail("The robot could not spin around. Give it more room and use a charged battery.");
                return true;
            }
            rate += Math.min(1, dt / 0.05) * ((h - before) / Math.max(1e-3, dt) - rate);
            before = h;
            if (stage < 2) {
                double way = stage == 0 ? 1 : -1;
                double left = (turnTo - h) * way;
                if (left > 0) {
                    // Push as hard as it takes to turn at a steady speed, so heavy and slow robots manage too.
                    double wanted = Math.min(2.8, 0.7 + left);
                    push = Math.max(0, Math.min(0.9, push + 0.4 * (wanted - rate * way) * dt));
                    drive(0, 0, way * Math.min(1, push + 0.06 * wanted));
                } else {
                    // Whole turns, so sliding around while spinning mostly cancels out.
                    double dh = h - lastH;
                    hh += dh * dh;
                    hf += dh * (f - lastF);
                    hr += dh * (r - lastR);
                    hl += dh * (l - lastL);
                    mark();
                    stage++;
                    push = 0.2;
                    turnTo = h0;
                }
                return false;
            }
            wheels.setPowers(0, 0, 0, 0);
            forwardLeft = -hf / hh;
            rightLeft = -hr / hh;
            strafeForward = hl / hh;
            if (Math.abs(forwardLeft) > 14 || Math.abs(strafeForward) > 14 || Math.abs(rightLeft) > 14) {
                fail(String.format(Locale.US,
                        "The odometry wheels seem to be %.0f and %.0f inches from the center, which is too far."
                                + " Check the odometry wheel type in Robot.java.", forwardLeft, strafeForward));
                return true;
            }
            if (twoForward && Math.abs(forwardLeft - rightLeft) < 3) {
                fail("The two forward odometry wheels seem to be in the same place. Check that they are not swapped"
                        + " with the strafe wheel.");
                return true;
            }
            if (tracker == null) startTracking();
            stillSince(0.35);
            return quiet();
        }
    }

    /** Drives back to a place near the start, so the test runs stay in a small area. */
    private final class GoTo extends Step {
        final Pose place;
        PathFollower follower;

        GoTo(double x, double y, double heading) {
            super("Moving to the next test");
            place = new Pose(x, y, heading);
        }

        @Override
        void begin() {
            // Before the numbers are known, typical ones are good enough to move slowly.
            Tuning gentle = new Tuning();
            gentle.staysDownUpTo(hardestPush);
            follower = new PathFollower(model == null ? DriveModel.untuned() : model, gentle);
            follower.limitSpeed(28);
            follower.hold(place, now);
        }

        @Override
        boolean run() {
            send(follower.update(now, clock.seconds(), tracker.pose(), tracker.velocity(), volts));
            follower.sent(sentAt, toWheels, volts);
            if (!follower.isDone() && elapsed() < 4) return false;
            wheels.setPowers(0, 0, 0, 0);
            stillSince(0.2);
            return quiet();
        }
    }

    /** Sends powers for the four wheels, given as if none were reversed. */
    private void send(double[] w) {
        double[] p = new double[4];
        for (int i = 0; i < 4; i++) p[i] = motorReversed[i] ? -w[i] : w[i];
        double from = clock.seconds();
        wheels.setPowers(p[0], p[1], p[2], p[3]);
        sentAt = (from + clock.seconds()) / 2;
        toWheels = w;
    }

    /**
     * One test run: full send at one power, then let the motors brake. It starts over if the wheels lift, or if the
     * robot has slipped too far to the side to begin with.
     */
    private final class Run extends Step {
        final int axis;
        final double power;
        final boolean broughtBack;
        final MotorDriver driver = new MotorDriver();
        double startF, startL, startH;
        boolean aimed, braking, lifted, landed;
        double brakeAt, liftedAt, lastX, lastSent, lastLean;
        double[] rough;

        Run(int axis, double power, boolean broughtBack) {
            super(new String[] {"Driving forward and back", "Sliding left and right", "Turning both ways"}[axis]
                    + ", power " + Math.round(Math.abs(power) * 100) + "%");
            this.axis = axis;
            this.power = power;
            this.broughtBack = broughtBack;
        }

        @Override
        void begin() {
            if (axis == 2) return;
            rough = roughly();
            head();
        }

        /** Heads for the middle of the end that this run goes to, so that one run after the other stays in the strip. */
        private void head() {
            Pose p = tracker.pose();
            double ahead = Math.max(12, EDGE - Math.signum(power) * p.x);
            double slant = Math.atan(-p.y / ahead) * Math.signum(power);
            headingGoal = h + Angles.wrap((axis == 1 ? SIDEWAYS : 0) + within(MOST_SLANT, slant) - p.heading);
        }

        private boolean limited() {
            return axis != 2 && hardestPush < 1e5;
        }

        /** kS, kV and kA from the runs so far in this direction. Good enough to go easy on a robot that tips. */
        private double[] roughly() {
            DriveModel typical = DriveModel.untuned();
            double[] found = null;
            if (logs[axis].starts.size() > 1) {
                logs[axis].close(0.6);
                logs[axis].look();
                found = fit(logs[axis], 0.03, 1000, 1);
            }
            return found != null ? found : axis == 0 ? new double[] {typical.kSx, typical.kVx, typical.kAx}
                    : new double[] {typical.kSy, typical.kVy, typical.kAy};
        }

        /** Hard braking can twist the robot. Turn it back first, or the next run goes off to the side. */
        private boolean aim() {
            double error = headingGoal - h, turning = tracker.velocity().omega;
            boolean there = Math.abs(error) < Math.toRadians(3) && Math.abs(turning) < 0.35;
            if (Double.isNaN(quietAt) && axis != 2 && !there && elapsed() < 1.2) {
                drive(0, 0, within(0.4, 1.2 * error + 0.1 * Math.signum(error) - 0.1 * turning));
                return false;
            }
            wheels.setPowers(0, 0, 0, 0);
            stillSince(0.12);
            if (!quiet()) return false;
            stepStarted = now;
            startF = f;
            startL = l;
            startH = h;
            lastX = 0;
            logs[axis].newRun();
            if (axis != 2) watch(true);
            return true;
        }

        private void again() {
            steps.add(index + 1, new GoTo(-Math.signum(power) * BACK_UP, 0, axis == 1 ? SIDEWAYS : 0));
            steps.add(index + 2, new Run(axis, power, true));
        }

        @Override
        boolean run() {
            Pose p = tracker.pose();
            if (!aimed) {
                if (axis != 2 && !broughtBack && Math.abs(p.y) > ASTRAY) {
                    again();
                    return true;
                }
                aimed = aim();
                return false;
            }
            double turned = h - startH;
            double x = axis == 0 ? f - startF + forwardLeft * turned
                    : axis == 1 ? l - startL - strafeForward * turned : turned;
            double speed = Math.abs(x - lastX) / Math.max(1e-3, dt);
            lastX = x;
            // Brake early enough to stop inside the test area. Coasting takes further than braking hard.
            boolean fast = Math.abs(power) > 0.8;
            double lag = speed * (dt + 0.02);
            double braked = speed * speed / Math.min(260, 1.7 * hardestPush);
            double toEdge = EDGE - Math.signum(power) * p.x;
            double left = Math.min(ROOM - 2 - Math.abs(x), toEdge) - lag;
            boolean full = axis != 2 && braked > left;
            boolean far = axis == 2 ? Math.abs(x) > 5.5 : full || !fast && 0.25 * speed > left;
            // A robot that slips can go astray.
            far |= Math.abs(p.x) > EDGE || Math.abs(p.y) > SIDE;
            if (!braking && (far || elapsed() > (axis == 2 ? 1.0 : 1.5))) {
                braking = true;
                brakeAt = now;
            }
            Twist moves = tracker.velocity();
            double moving = axis == 2 ? 0 : axis == 0 ? moves.vx : moves.vy;
            if (lean > LIFTED && !lifted) {
                lifted = braking = true;
                liftedAt = now;
                wheelsLifted(logs[axis].push(0.15));
                logs[axis].spoilRun();
            }
            if (lifted && !landed) {
                setDown(moving, x);
                return false;
            }
            // The fast runs also brake as hard as they can, to find out how hard that is.
            boolean hard = braking && axis != 2 && speed > 12 && (fast && now - brakeAt < 0.6 || full);
            double sent = !braking ? power : hard ? -Math.signum(power) : 0;
            double hold = 0, back = 0;
            if (axis != 2 && !braking) head();
            if (axis != 2 && (!braking || hard)) {
                hold = within(0.15, 1.5 * (headingGoal - h) - 0.1 * moves.omega);
                // At full power, a robot with a twisted frame slides off its line. That is part of what this measures, but only while
                // it takes off. After that it has to stay in the strip.
                if (!braking && elapsed() > 0.3) back = within(0.2, -0.03 * (axis == 0 ? moves.vy : moves.vx));
                sent *= 1 - Math.max(0, Math.abs(sent) + Math.abs(hold) + Math.abs(back) - 1); // leave room for both
            }
            double felt = sent;
            if (limited()) {
                double rolls = rough[1] * moving;
                double wanted = MotorDriver.gently(
                        sent * volts, moving, rough[0], rough[1], rough[2] * hardestPush);
                held |= Math.abs(wanted - sent * volts) > 0.5;
                sent = driver.power(wanted, rolls, volts);
                felt = (rolls + MotorDriver.push(sent, volts, rolls)) / volts;
                if (sent == 0) hold = back = 0;
            }
            lastSent = sent;
            if (axis == 0) drive(sent, back, hold);
            else if (axis == 1) drive(back, sent, hold);
            else drive(0, 0, sent);
            // A motor that rolls freely feels only its own volts, and those are a guess.
            logs[axis].add(now, sentAt, felt, volts, x, lean, Math.abs(felt - sent) > 0.02, moves, toWheels);
            if (!braking && elapsed() > 0.8 && Math.abs(x) < (axis == 2 ? 0.2 : 1) && Math.abs(power) > 0.5) {
                fail("The robot did not move. Check the battery and that nothing is in the way.");
                return true;
            }
            if (!braking || now - brakeAt < 0.45) return false;
            watch(false);
            if (lifted) again();
            return true;
        }

        /** Gets all the wheels back on the floor. After that the robot brakes as always, but not as hard. */
        private void setDown(double moving, double x) {
            // Push the other way while it still tips. While it falls back, slow it down a little.
            double back = rough[1] * moving, little = 0.7 * rough[2] * hardestPush;
            double wanted = lean > lastLean ? back - Math.signum(lastSent) * little
                    : MotorDriver.gently(-Math.signum(moving) * volts, moving, rough[0], rough[1], little);
            double sent = driver.power(wanted, back, volts);
            drive(axis == 0 ? sent : 0, axis == 1 ? sent : 0, 0);
            logs[axis].add(now, sentAt, sent, volts, x, lean, true, tracker.velocity(), toWheels);
            landed = lean < DOWN || now - liftedAt > 1;
            lastLean = lean;
            brakeAt = now;
        }
    }

    /** Drives a short path with what was learned and records how closely it was followed. */
    private final class TestPath extends Step {
        PathFollower follower;
        Path path;
        double worst, longestPause, arrivedAt = Double.NaN;
        Pose origin;
        boolean lifted;

        TestPath() {
            super("Checking the result with a short path");
        }

        @Override
        void begin() {
            odometry.calibrate(pods());
            odometry.update();
            restartClock();
            origin = odometry.pose();
            watch(true);
            follower = new PathFollower(model, robot.tuning());
            path = Path.from(0, 0, 0).lineTo(24, 0).curveTo(new Vec2(24, 16), new Vec2(34.7, 0), new Vec2(34.7, 16)).turnTo(90)
                    .curveTo(8, 16, 0, 0).turnTo(0).build();
            follower.follow(path, now, volts);
        }

        @Override
        boolean run() {
            Pose p = odometry.pose().relativeTo(origin);
            if (lean > LIFTED && !lifted) {
                lifted = true;
                wheelsLifted(Math.min(hardestPush, Math.max(model.maxAccelX, model.maxBrakeX)));
                robot.tuning().staysDownUpTo(staysDownUpTo());
                result = result.withHardestPush(staysDownUpTo());
            }
            send(follower.update(now, clock.seconds(), p, odometry.velocity(), volts));
            follower.sent(sentAt, toWheels, volts);
            if (follower.mode() == PathFollower.Mode.PATH) {
                worst = Math.max(worst, Math.abs(follower.positionError()));
                longestPause = Math.max(longestPause, dt);
            }
            if (!follower.isDone() || elapsed() < path.length() / 200) return false;
            // It counts as arrived a little early, and closes the last gap while it holds.
            if (Double.isNaN(arrivedAt)) arrivedAt = now;
            if (now - arrivedAt < 0.5) return false;
            watch(false);
            testError = worst;
            testEnd = p.distanceTo(path.end());
            if (lifted) {
                steps.add(new GoTo(TEST_FROM_X, TEST_FROM_Y, 0));
                steps.add(new TestPath());
            }
            if (worst > 6 && longestPause > 0.1) {
                fail(String.format(Locale.US, "The robot strayed %.1f inches from its test path because the Control Hub"
                        + " stopped for %.1f seconds. Restart the robot and tune again.", worst, longestPause));
            } else if (worst > 6) {
                fail(String.format(Locale.US, "The robot strayed %.1f inches from its test path. Check that the wheels"
                        + " and the odometry wheels are tight, charge the battery and tune again.", worst));
            }
            return true;
        }
    }

    // ---- Turning recordings into numbers -----------------------------------------------------------------

    /** Everything recorded while testing one direction of movement. */
    private static final class Log {
        /** For each loop: when the sensors were read, and the power that the wheels got at the moment {@code at} after that. */
        double[] t = new double[4096], u = new double[4096], at = new double[4096];
        double[] v = new double[4096], x = new double[4096], lean = new double[4096];
        boolean[] guess = new boolean[4096]; // the motors rolled freely, so nobody knows which volts they felt
        double[][] speed = new double[3][4096], wheels = new double[4][4096]; // ahead, left and turning, and the power of each wheel
        int n;
        final List<Integer> starts = new ArrayList<>();
        final List<Integer> spoiled = new ArrayList<>(); // runs in which the wheels lifted

        void newRun() {
            starts.add(n);
        }

        /** The run going on now is no good for measuring. */
        void spoilRun() {
            spoiled.add(starts.size() - 1);
        }

        /** How hard the robot was pushed in the last moments, in in/s^2. */
        double push(double seconds) {
            int to = n - 1, first = starts.get(starts.size() - 1), middle = to;
            while (middle > first && t[to] - t[middle] < seconds / 2) middle--;
            int from = middle;
            while (from > first && t[to] - t[from] < seconds) from--;
            if (from == middle) return 0;
            double before = (x[middle] - x[from]) / (t[middle] - t[from]);
            double after = (x[to] - x[middle]) / (t[to] - t[middle]);
            return Math.abs(after - before) / ((t[to] - t[from]) / 2);
        }

        void add(double time, double sent, double power, double volts, double position, double leaning, boolean guessed,
                Twist moves, double[] powers) {
            if (n == t.length) {
                t = Arrays.copyOf(t, n * 2);
                u = Arrays.copyOf(u, n * 2);
                at = Arrays.copyOf(at, n * 2);
                v = Arrays.copyOf(v, n * 2);
                x = Arrays.copyOf(x, n * 2);
                lean = Arrays.copyOf(lean, n * 2);
                guess = Arrays.copyOf(guess, n * 2);
                for (int k = 0; k < 3; k++) speed[k] = Arrays.copyOf(speed[k], n * 2);
                for (int k = 0; k < 4; k++) wheels[k] = Arrays.copyOf(wheels[k], n * 2);
            }
            t[n] = time;
            at[n] = sent;
            u[n] = power;
            v[n] = volts;
            x[n] = position;
            lean[n] = leaning;
            guess[n] = guessed;
            speed[0][n] = moves.vx;
            speed[1][n] = moves.vy;
            speed[2][n] = moves.omega;
            for (int k = 0; k < 4; k++) wheels[k][n] = powers[k];
            n++;
        }

        int end(int run) {
            return run + 1 < starts.size() ? starts.get(run + 1) : n;
        }

        /** The volts sent since the run began, added up over time, at each moment {@code at}. */
        double[] voltSeconds;

        /**
         * True for entries next to a pause. A hub sometimes stops for a moment, and then a reading and its
         * time can be far apart, which looks like a sudden jump in speed. Also true for a single wrong reading.
         */
        boolean[] nearPause;

        /** Works out the two lists above, once the driving is over. */
        void close(double jump) {
            voltSeconds = new double[n];
            nearPause = new boolean[n];
            double[] loops = new double[n];
            int count = 0;
            for (int run = 0; run < starts.size(); run++) {
                for (int i = starts.get(run) + 1; i < end(run); i++) {
                    loops[count++] = t[i] - t[i - 1];
                    voltSeconds[i] = voltSeconds[i - 1] + u[i - 1] * v[i - 1] * (at[i] - at[i - 1]);
                }
            }
            if (count == 0) return;
            Arrays.sort(loops, 0, count);
            double loop = loops[count / 2], pause = Math.max(0.025, 2.5 * loop);
            stretch = Math.max(0.1, 5.5 * loop);
            for (int i = 1; i < n; i++) {
                if (t[i] - t[i - 1] < pause) continue;
                for (int k = i - 1; k <= Math.min(n - 1, i + 1); k++) nearPause[k] = true;
            }
            for (int run = 0; run < starts.size(); run++) {
                for (int i = starts.get(run) + 1; i < end(run) - 1; i++) {
                    if (Math.abs(x[i] - (x[i - 1] + x[i + 1]) / 2) > jump) nearPause[i] = true;
                }
            }
        }

        final List<Window> windows = new ArrayList<>();
        private double[] travel, voltTravel;

        /** Seconds that accelerations are measured over. A tenth, or longer when the loops are slow. */
        private double stretch;

        /** Finds the acceleration in every short stretch of time. Call it after {@link #close}. */
        void look() {
            windows.clear();
            travel = new double[n];
            voltTravel = new double[n];
            for (int run = 0; run < starts.size(); run++) {
                for (int i = starts.get(run) + 1; i < end(run); i++) {
                    double passed = at[i] - at[i - 1];
                    travel[i] = travel[i - 1] + (x[i] + x[i - 1]) / 2 * (t[i] - t[i - 1]);
                    voltTravel[i] = voltTravel[i - 1] + (voltSeconds[i - 1] + u[i - 1] * v[i - 1] * passed / 2) * passed;
                }
            }
            int skip = 1 + n / 6000; // enough for a good fit, however quick the loops were
            for (int run = 0; run < starts.size(); run++) {
                if (spoiled.contains(run)) continue;
                int from = starts.get(run), to = end(run), j = from;
                for (int i = from; i < to; i += skip) {
                    while (j < to && t[j] - t[i] < stretch) j++;
                    if (j >= to) break;
                    if (j - i < 4 || t[j] - t[i] > 1.5 * stretch) continue;
                    boolean unclear = false;
                    for (int k = i; k <= j; k++) unclear |= nearPause[k];
                    for (int k = j; k >= from && t[k] > t[i] - 0.05; k--) unclear |= guess[k];
                    if (!unclear) windows.add(new Window(this, run, i, j));
                }
            }
        }

        /** The volts that were at work in a window, if they took this long to get there. */
        double meanVolts(Window w, double delay) {
            double sum = 0;
            int k = Math.max(starts.get(w.run), w.from - 1);
            while (k > starts.get(w.run) && at[k] > t[w.from] - delay) k--;
            for (int i = w.from; i <= w.to; i++) {
                double felt = t[i] - delay;
                while (k + 1 < i && at[k + 1] <= felt) k++;
                double past = Math.max(0, felt - at[k]);
                sum += w.weights[i - w.from] * (voltTravel[k] + voltSeconds[k] * past + u[k] * v[k] * past * past / 2);
            }
            return sum;
        }
    }

    /** A short stretch of a test run. */
    private static final class Window {
        final int run, from, to;

        /** Adding up positions with these weights gives the bend of the best parabola through them. */
        final double[] weights;

        final double accel, speed, moved, noise;
        final boolean turnsBack;

        Window(Log d, int run, int from, int to) {
            this.run = run;
            this.from = from;
            this.to = to;
            int n = to - from + 1;
            double[] z = new double[n], u = new double[n];
            double mean = 0, meanSquare = 0;
            for (int i = 0; i < n; i++) mean += (d.t[from + i] - d.t[from]) / n;
            for (int i = 0; i < n; i++) {
                u[i] = d.t[from + i] - d.t[from] - mean;
                meanSquare += u[i] * u[i] / n;
            }
            double cube = 0;
            for (double v : u) cube += v * v * v / n;
            double sum = 0;
            for (int i = 0; i < n; i++) {
                z[i] = u[i] * u[i] - meanSquare - cube / meanSquare * u[i];
                sum += z[i] * z[i];
            }
            weights = z;
            double a = 0, travelled = 0, middle = 0, slope = 0;
            for (int i = 0; i < n; i++) {
                weights[i] *= 2 / sum;
                a += weights[i] * d.x[from + i];
                travelled += weights[i] * d.travel[from + i];
                middle += d.x[from + i] / n;
                slope += u[i] * d.x[from + i] / n / meanSquare;
            }
            accel = a;
            speed = travelled;
            moved = d.x[to] - d.x[from];
            double left = 0;
            for (int i = 0; i < n; i++) {
                double bend = a / 2 * (u[i] * u[i] - meanSquare - cube / meanSquare * u[i]);
                double miss = d.x[from + i] - middle - slope * u[i] - bend;
                left += miss * miss;
            }
            noise = left / Math.max(1, n - 3) * 4 / sum;
            // Standing still or turning around in the middle: friction changes sides, which one number cannot tell.
            double early = d.x[from + n / 3] - d.x[from], late = d.x[to] - d.x[to - n / 3];
            turnsBack = early * late <= 0;
        }
    }

    private PodCalibration pods() {
        return new PodCalibration(forwardLeft, rightLeft, strafeForward, forwardReversed, rightReversed, strafeReversed);
    }

    private void solve() {
        double[] scale = {1, 1, 12}; // so that slow turning counts like slow driving
        double[] grip = new double[3];
        double[] brake = new double[3];
        double[] clean = new double[3]; // pushed harder than this, wheels slip
        for (int a = 0; a < 3; a++) {
            logs[a].close(a == 2 ? 0.15 : 0.6);
            logs[a].look();
            grip[a] = hardest(logs[a], false);
            brake[a] = Math.max(grip[a], hardest(logs[a], true));
            clean[a] = 0.72 * grip[a];
            if (held && a != 2) {
                // Close to tipping over, the wheels on the light side slip.
                clean[a] = Math.min(clean[a], 0.75 * hardestPush);
                // The tires never slipped. They hold more than the robot may use, and how much more does not matter.
                grip[a] = Math.max(grip[a], 1.3 * hardestPush);
                brake[a] = Math.max(brake[a], grip[a]);
            }
        }
        // The delay is the same for all three, so choose the one that explains all of them best.
        double bestDelay = 0.03, bestScore = Double.MAX_VALUE;
        for (double delay = 0; delay <= 0.1001; delay += 0.002) {
            double score = 0;
            for (int a = 0; a < 3; a++) {
                double[] fit = fit(logs[a], delay, clean[a], scale[a]);
                score += fit == null ? 1e6 : fit[3];
            }
            if (score < bestScore) {
                bestScore = score;
                bestDelay = delay;
            }
        }
        double[][] fits = new double[3][];
        for (int a = 0; a < 3; a++) {
            fits[a] = fit(logs[a], bestDelay, clean[a], scale[a]);
            if (fits[a] == null) {
                fail("There was not enough clean motion to measure. Give the robot more room and tune again.");
                return;
            }
        }
        fitError = Math.sqrt(bestScore / 3);
        if (fitError > WORST_FIT) {
            fail(String.format(Locale.US, "The measurements do not fit together (they are off by %.1f V). Check that the"
                    + " wheels and the odometry wheels are tight, charge the battery and tune again.", fitError));
            return;
        }
        model = new DriveModel(
                Math.max(0, fits[0][0]), Math.max(0, fits[1][0]), Math.max(0, fits[2][0]),
                fits[0][1], fits[1][1], fits[2][1],
                Math.max(0.004, fits[0][2]), Math.max(0.004, fits[1][2]), Math.max(0.03, fits[2][2]),
                grip[0], grip[1], grip[2], brake[0], brake[1], bestDelay);
        if (!model.isPlausible()) {
            fail("The measurements do not add up. Check that every wheel turns freely, then tune again.");
            return;
        }
        model = withWeight().withBatterySag(batterySag());
        result = robot.calibration().withDrive(motorReversed, pods(), model).withOdometry(robot.odometryKind())
                .withHardestPush(staysDownUpTo());
        robot.tuning().staysDownUpTo(staysDownUpTo());
    }

    /**
     * Finds out how much the wheels hold, and then how the robot's weight stands on them, from how it turns and slides to the side
     * when it takes off.
     */
    private DriveModel withWeight() {
        double holds = playRunsTo(MotionObserver.whileTuning(model)).floor();
        return playRunsTo(new MotionObserver(model.withHolds(holds))).learned();
    }

    /** Plays the test runs to the part of Lodestar that watches the robot while it drives. */
    private MotionObserver playRunsTo(MotionObserver observer) {
        for (Log d : logs) {
            for (int run = 0; run < d.starts.size(); run++) {
                if (d.spoiled.contains(run)) continue;
                observer.reset();
                for (int i = d.starts.get(run); i < d.end(run); i++) {
                    observer.measure(d.t[i], new Twist(d.speed[0][i], d.speed[1][i], d.speed[2][i]));
                    observer.sent(d.at[i], new double[] {d.wheels[0][i], d.wheels[1][i], d.wheels[2][i], d.wheels[3][i]}, d.v[i]);
                }
            }
        }
        return observer;
    }

    /**
     * How far the battery drops while the wheels push. That differs from battery to battery, and with every plug on the way.
     *
     * <p>This plays the test runs to the model that foretells the battery in a match. It gets no more readings than there, because many
     * readings right after each other all have the same mistakes in them, and it would believe those. So all of them take four times.
     */
    private double batterySag() {
        double sum = 0;
        int times = 4;
        for (int time = 0; time < times; time++) {
            BatteryModel battery = new BatteryModel();
            for (Log d : logs) {
                for (int run = 0; run < d.starts.size(); run++) {
                    int first = d.starts.get(run);
                    double next = d.t[first] + BatteryModel.EVERY * time / times;
                    for (int i = first + 1; i < d.end(run); i++) {
                        if (d.t[i] < next) continue;
                        next = d.t[i] + BatteryModel.EVERY;
                        // When it was read, the wheels still had the powers of the loop before.
                        double[] powers = {d.wheels[0][i - 1], d.wheels[1][i - 1], d.wheels[2][i - 1], d.wheels[3][i - 1]};
                        battery.read(d.t[i], d.v[i],
                                WheelSolver.load(model, powers, d.v[i], d.speed[0][i], d.speed[1][i], d.speed[2][i]));
                    }
                }
            }
            sum += battery.sag();
        }
        return sum / times;
    }

    /**
     * How hard the robot sped up or braked in its fast runs. Each run counts once, with its best tenth of a
     * second, so that noise in single readings cannot pass for grip. Braking takes the weaker direction,
     * because the robot has to be able to stop either way.
     */
    private static double hardest(Log d, boolean braking) {
        List<Double> best = new ArrayList<>();
        for (int run = 0; run < d.starts.size(); run++) {
            double top = 0;
            for (Window w : d.windows) {
                if (w.run != run) continue;
                // The largest of many readings is too large by about their noise.
                double a = w.accel * Math.signum(w.moved) * (braking ? -1 : 1) - Math.sqrt(w.noise);
                if (a > top) top = a;
            }
            best.add(top);
        }
        Collections.sort(best);
        int n = best.size();
        if (n < 2) return 1;
        // The two runs at full power are the two hardest.
        return Math.max(1, braking ? best.get(n - 2) : (best.get(n - 1) + best.get(n - 2)) / 2);
    }

    /**
     * Fits acceleration = (volts - kS sign(v) - kV v) / kA over short windows of time.
     *
     * <p>A window's acceleration is the bend of the best parabola through its positions. What the volts and the
     * speed did in the meantime is weighted in the same way. That leaves all the noise of the readings on the
     * left side, where it averages out. On the right side it would make the robot look quicker than it is.
     *
     * @return kS, kV, kA and the mean squared error in volts without the noise, or null if there is too little data
     */
    private static double[] fit(Log d, double delay, double clean, double scale) {
        double[] model = null;
        for (int pass = 0; pass < 3; pass++) {
            double[][] m = new double[3][4];
            double error = 0, noise = 0;
            int used = 0;
            for (Window w : d.windows) {
                double speed = w.speed, s = Math.signum(speed);
                if (Math.abs(speed) * scale < 5 || w.turnsBack) continue;
                double volts = d.meanVolts(w, delay);
                // Slipping tires hide what the motors are doing. Judge that by what the motors ask for, once known.
                double push = model == null ? w.accel : (volts - model[0] * s - model[1] * speed) / model[2];
                if (Math.abs(push) > clean) continue;
                double[] row = {volts, s, speed};
                for (int a = 0; a < 3; a++) {
                    for (int b = 0; b < 3; b++) m[a][b] += row[a] * row[b];
                    m[a][3] += row[a] * w.accel;
                }
                if (model != null) {
                    double miss = w.accel - push;
                    error += miss * miss;
                    noise += w.noise;
                }
                used++;
            }
            if (used < 25) return null;
            double[] x = solve3(m);
            if (x == null || x[0] <= 0) return null;
            if (pass == 2) {
                double left = Math.max(0, error - noise) / used;
                return new double[] {model[0], model[1], model[2], left * model[2] * model[2]};
            }
            model = new double[] {-x[1] / x[0], -x[2] / x[0], 1 / x[0]};
        }
        return null;
    }

    private static double[] solve3(double[][] m) {
        for (int c = 0; c < 3; c++) {
            int best = c;
            for (int i = c + 1; i < 3; i++) if (Math.abs(m[i][c]) > Math.abs(m[best][c])) best = i;
            if (Math.abs(m[best][c]) < 1e-12) return null;
            double[] swap = m[c];
            m[c] = m[best];
            m[best] = swap;
            for (int i = 0; i < 3; i++) {
                if (i == c) continue;
                double k = m[i][c] / m[c][c];
                for (int j = c; j < 4; j++) m[i][j] -= k * m[c][j];
            }
        }
        return new double[] {m[0][3] / m[0][0], m[1][3] / m[1][1], m[2][3] / m[2][2]};
    }

    // ---- Results -----------------------------------------------------------------------------------------

    /** What the robot is doing now. */
    public String label() {
        return step == null ? "Starting" : step.label;
    }

    /** Progress from 0 to 1. */
    public double progress() {
        return finished && problem == null ? 1 : Math.max(0, index) / (double) steps.size();
    }

    public boolean isFinished() {
        return finished;
    }

    /** What went wrong and how to fix it, or null. */
    public String problem() {
        return problem;
    }

    /** The new calibration, once tuning has finished without a problem. */
    public RobotCalibration result() {
        return problem == null && finished ? result : null;
    }

    /** How far the measurements were from the fitted model, in volts. Under 0.5 is good. */
    public double fitErrorVolts() {
        return fitError;
    }

    /** The furthest the robot strayed from the path in the final check, inches. */
    public double testPathError() {
        return testError;
    }

    /** What was learned, in plain words. */
    public List<String> summary() {
        List<String> out = new ArrayList<>();
        if (problem != null) {
            out.add(problem);
            return out;
        }
        if (result == null) return out;
        StringBuilder reversed = new StringBuilder();
        for (int i = 0; i < 4; i++) {
            if (motorReversed[i]) reversed.append(reversed.length() == 0 ? "" : ", ").append(WHEELS[i]);
        }
        out.add("Reversed motors: " + (reversed.length() == 0 ? "none" : reversed));
        if (twoForward) {
            out.add(String.format(Locale.US, "Forward wheels: %.2f in left and %.2f in right of its turning point",
                    forwardLeft, -rightLeft));
        } else {
            out.add(String.format(Locale.US, "Forward wheel: %.2f in %s of its turning point",
                    Math.abs(forwardLeft), forwardLeft >= 0 ? "left" : "right"));
        }
        out.add(String.format(Locale.US, "Strafe wheel: %.2f in %s its turning point",
                Math.abs(strafeForward), strafeForward >= 0 ? "in front of" : "behind"));
        out.add(String.format(Locale.US, "Top speed at 12 V: %.0f in/s forward, %.0f in/s sideways, %.0f deg/s turning",
                model.topSpeedForward(12), model.topSpeedStrafe(12), Math.toDegrees(model.topSpeedTurn(12))));
        out.add(String.format(Locale.US, "Grip: speeds up at %.0f in/s^2 and brakes at %.0f; sideways %.0f and %.0f",
                model.maxAccelX, model.maxBrakeX, model.maxAccelY, model.maxBrakeY));
        if (lifts > 0) {
            out.add(String.format(Locale.US, "Its wheels lifted, so from now on Lodestar pushes at most %.0f in/s^2.",
                    staysDownUpTo()));
        }
        out.add(String.format(Locale.US, "Reaction time: %.0f ms", model.latency * 1000));
        if (Math.abs(model.twist) > DriveModel.TWISTED) {
            out.add("The " + (model.twist > 0 ? "front left and back right" : "front right and back left") + " wheels carry less"
                    + " weight than the other two. Lodestar makes up for that, but look if the frame is twisted: slide a sheet of"
                    + " paper under each wheel.");
        }
        out.add(String.format(Locale.US, "Test path: strayed %.2f in at most, stopped %.2f in from the end",
                testError, testEnd));
        out.addAll(notes);
        return out;
    }
}
