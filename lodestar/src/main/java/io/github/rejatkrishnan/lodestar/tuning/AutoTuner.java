package io.github.rejatkrishnan.lodestar.tuning;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.control.DriveModel;
import io.github.rejatkrishnan.lodestar.control.Drivetrain;
import io.github.rejatkrishnan.lodestar.control.PathFollower;
import io.github.rejatkrishnan.lodestar.control.Tuning;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.Csv;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.localization.Odometry;
import io.github.rejatkrishnan.lodestar.localization.PodCalibration;
import io.github.rejatkrishnan.lodestar.localization.WheelOdometry;
import io.github.rejatkrishnan.lodestar.path.Path;
import java.util.ArrayList;
import java.util.Arrays;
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
 * <p>The robot's center stays within about 24 inches of where it started, so an area 3 tiles by 3 tiles is
 * enough. The "Lodestar 1: Auto Tune" OpMode runs this on a robot, and the simulator runs the same code.
 */
public final class AutoTuner {
    private static final double BACK_UP = 18; // inches behind the start that a test run begins
    private static final double ROOM = 38; // inches a test run may use, including braking
    private static final double EDGE = 23; // inches from the start where every test run ends
    private static final double[] LEVELS = {0.30, 0.55, 1.0};
    private static final double WORST_FIT = 1.5; // volts; a healthy robot is under 0.5
    private static final String[] WHEELS = {"front left", "front right", "back left", "back right"};

    private final LodestarRobot robot;
    private final RobotHardware hardware;
    private final Odometry odometry;
    private final Drivetrain wheels;
    private final Clock clock;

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
    private final List<String> notes = new ArrayList<>();

    // Latest readings, with the pod directions found so far applied.
    private double now, dt, volts, f, r, l, h;
    private boolean twoForward;
    private double headingGoal;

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
        now = clock.seconds();

        steps.add(new Rest("Checking the gyro", 0.6, this::checkStill));
        for (int i = 0; i < 4; i++) steps.add(new Pulse(i));
        steps.add(new Direction(true));
        steps.add(new Direction(false));
        steps.add(new Spin());
        steps.add(new GoTo(-BACK_UP, 0));
        for (double level : LEVELS) {
            for (int way = 1; way >= -1; way -= 2) steps.add(new Run(0, level * way));
        }
        steps.add(new GoTo(0, -BACK_UP));
        for (double level : LEVELS) {
            for (int way = 1; way >= -1; way -= 2) steps.add(new Run(1, level * way));
        }
        steps.add(new GoTo(0, 0));
        for (double level : LEVELS) {
            for (int way = 1; way >= -1; way -= 2) steps.add(new Run(2, level * way));
        }
        steps.add(new Rest("Working out the numbers", 0.1, this::solve));
        steps.add(new GoTo(-10, -14));
        steps.add(new TestPath());
    }

    /** Runs one loop. Returns true when tuning has finished or failed. */
    public boolean step() {
        if (finished) return true;
        hardware.beginLoop();
        odometry.update();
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
        if (!finished && logs[0].n > 0) hardware.saveLog("tune", this::table);
        finished = true;
    }

    /** The raw measurements, for anyone who wants to look at them later. */
    private String table() {
        String[] names = {"forward", "left", "turn"};
        StringBuilder b = new StringBuilder("test,run,seconds,power,volts,position\n");
        for (int a = 0; a < 3; a++) {
            Log d = logs[a];
            for (int run = 0; run < d.starts.size(); run++) {
                for (int i = d.starts.get(run); i < d.end(run); i++) {
                    b.append(names[a]).append(',').append(run);
                    for (double v : new double[] {d.t[i] - logs[0].t[0], d.u[i], d.v[i], d.x[i]}) {
                        b.append(',');
                        Csv.number(b, v);
                    }
                    b.append('\n');
                }
            }
        }
        return b.toString();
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
        for (int i = 0; i < 4; i++) p[i] *= (motorReversed[i] ? -1 : 1) / max;
        wheels.setPowers(p[0], p[1], p[2], p[3]);
    }

    private void fail(String message) {
        problem = message;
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

    /** Turns one wheel. The way the robot twists says which way the motor went. */
    private final class Pulse extends Step {
        final int wheel;
        double startHeading, power;

        Pulse(int wheel) {
            super("Turning the " + WHEELS[wheel] + " wheel");
            this.wheel = wheel;
        }

        @Override
        void begin() {
            startHeading = h;
            power = 0;
        }

        @Override
        boolean run() {
            double turned = h - startHeading;
            // Push harder until the robot clearly moves, so this works on light and heavy robots.
            if (elapsed() < 1.2 && Math.abs(turned) < Math.toRadians(5)) {
                power = Math.min(1, 0.35 + elapsed() * 0.6);
                double[] p = new double[4];
                p[wheel] = power;
                wheels.setPowers(p[0], p[1], p[2], p[3]);
                return false;
            }
            wheels.setPowers(0, 0, 0, 0);
            if (Math.abs(turned) < Math.toRadians(1.5)) {
                fail("The " + WHEELS[wheel] + " motor (\"" + robot.motorNames()[wheel]
                        + "\") did not move the robot. Check its cable and its name in the configuration.");
                return true;
            }
            boolean leftSide = wheel == 0 || wheel == 2;
            // A left wheel driving forward turns the robot clockwise, and a right one the other way.
            motorReversed[wheel] = (turned > 0) == leftSide;
            stillSince(0.25);
            return quiet();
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

    /** Drives a little way forward or left to see which way the odometry wheels count. */
    private final class Direction extends Step {
        final boolean forward;
        double f0, r0, l0;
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
            if (decided) return quiet();
            double df = f - f0, dr = r - r0, dl = l - l0;
            double moved = Math.abs(forward ? df : dl);
            if (elapsed() < 1.5 && moved < 5) {
                double p = Math.min(0.5, 0.25 + 0.3 * elapsed());
                double hold = Math.max(-0.25, Math.min(0.25, 1.2 * (headingGoal - h)));
                drive(forward ? p : 0, forward ? 0 : p, hold);
                return false;
            }
            wheels.setPowers(0, 0, 0, 0);
            if (Math.abs(h - headingGoal) > Math.toRadians(40)) {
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
            if (forward) {
                forwardReversed ^= df < 0;
                if (twoForward) {
                    if (Math.abs(dr) < 1.5) {
                        fail("The right odometry wheel did not turn. Check its cable and that it touches the floor.");
                        return true;
                    }
                    rightReversed ^= dr < 0;
                }
            } else {
                strafeReversed ^= dl < 0;
            }
            // Decide once: from now on the readings have their new signs, and the ones from the start do not.
            decided = true;
            stillSince(0.25);
            return false;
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
        final double x, y;
        PathFollower follower;

        GoTo(double x, double y) {
            super("Moving to the next test");
            this.x = x;
            this.y = y;
        }

        @Override
        void begin() {
            // Before the numbers are known, typical ones are good enough to move slowly.
            follower = new PathFollower(model == null ? DriveModel.untuned() : model, new Tuning());
            follower.limitSpeed(28);
            follower.hold(new Pose(x, y, 0), now);
        }

        @Override
        boolean run() {
            send(follower.update(now, clock.seconds(), tracker.pose(), tracker.velocity(), volts));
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
        wheels.setPowers(p[0], p[1], p[2], p[3]);
    }

    /** One test run: full send at one power, then let the motors brake. */
    private final class Run extends Step {
        final int axis;
        final double power;
        double startF, startL, startH;
        boolean aimed, braking;
        double brakeAt, lastX;

        Run(int axis, double power) {
            super(new String[] {"Driving forward and back", "Sliding left and right", "Turning both ways"}[axis]
                    + ", power " + Math.round(Math.abs(power) * 100) + "%");
            this.axis = axis;
            this.power = power;
        }

        @Override
        void begin() {
            aimed = false;
            braking = false;
            headingGoal = h - tracker.pose().heading; // the way the robot faced when tuning began
        }

        /** Hard braking can twist the robot. Turn it back first, or the next run goes off to the side. */
        private boolean aim() {
            double error = headingGoal - h;
            if (Double.isNaN(quietAt) && axis != 2 && Math.abs(error) > Math.toRadians(4) && elapsed() < 1.2) {
                drive(0, 0, Math.max(-0.4, Math.min(0.4, 1.2 * error + 0.1 * Math.signum(error))));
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
            return true;
        }

        @Override
        boolean run() {
            if (!aimed) {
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
            boolean full = axis != 2 && Math.abs(x) + lag + speed * speed / 260 + 2 > ROOM;
            boolean far = axis == 2 ? Math.abs(x) > 5.5 : full || !fast && Math.abs(x) + lag + 0.25 * speed + 2 > ROOM;
            // A robot that slips can go astray.
            Pose p = tracker.pose();
            far |= Math.max(Math.abs(p.x), Math.abs(p.y)) > EDGE;
            if (!braking && (far || elapsed() > (axis == 2 ? 1.0 : 1.5))) {
                braking = true;
                brakeAt = now;
            }
            // The fast runs also brake as hard as they can, to find out how hard that is.
            boolean hard = braking && axis != 2 && speed > 12 && (fast && now - brakeAt < 0.6 || full);
            double sent = !braking ? power : hard ? -Math.signum(power) : 0;
            double hold = 0;
            if (axis != 2 && (!braking || hard)) {
                hold = Math.max(-0.15, Math.min(0.15, 1.5 * (headingGoal - h)));
                sent *= 1 - Math.max(0, Math.abs(sent) + Math.abs(hold) - 1); // leave room for the turning
            }
            logs[axis].add(now, sent, volts, x);
            if (braking && !hard) wheels.setPowers(0, 0, 0, 0);
            else drive(axis == 0 ? sent : 0, axis == 1 ? sent : 0, axis == 2 ? sent : hold);
            if (!braking && elapsed() > 0.8 && Math.abs(x) < (axis == 2 ? 0.2 : 1) && Math.abs(power) > 0.5) {
                fail("The robot did not move. Check the battery and that nothing is in the way.");
                return true;
            }
            return braking && now - brakeAt > 0.45;
        }
    }

    /** Drives a short path with what was learned and records how closely it was followed. */
    private final class TestPath extends Step {
        PathFollower follower;
        Path path;
        double worst, longestPause, arrivedAt = Double.NaN;
        Pose origin;

        TestPath() {
            super("Checking the result with a short path");
        }

        @Override
        void begin() {
            odometry.calibrate(pods());
            odometry.update();
            restartClock();
            origin = odometry.pose();
            follower = new PathFollower(model, robot.tuning());
            path = Path.from(0, 0, 0).curveTo(18, 0, 18, 16).turnTo(90).curveTo(18, 30, 2, 24)
                    .lineTo(0, 0).turnTo(0).build();
            follower.follow(path, now, volts);
        }

        @Override
        boolean run() {
            Pose p = odometry.pose().relativeTo(origin);
            send(follower.update(now, clock.seconds(), p, odometry.velocity(), volts));
            if (follower.mode() == PathFollower.Mode.PATH) {
                worst = Math.max(worst, Math.abs(follower.positionError()));
                longestPause = Math.max(longestPause, dt);
            }
            if (!follower.isDone() || elapsed() < path.length() / 200) return false;
            // It counts as arrived a little early, and closes the last gap while it holds.
            if (Double.isNaN(arrivedAt)) arrivedAt = now;
            if (now - arrivedAt < 0.5) return false;
            testError = worst;
            testEnd = p.distanceTo(path.end());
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
        double[] t = new double[4096], u = new double[4096], v = new double[4096], x = new double[4096];
        int n;
        final List<Integer> starts = new ArrayList<>();

        void newRun() {
            starts.add(n);
        }

        void add(double time, double power, double volts, double position) {
            if (n == t.length) {
                t = Arrays.copyOf(t, n * 2);
                u = Arrays.copyOf(u, n * 2);
                v = Arrays.copyOf(v, n * 2);
                x = Arrays.copyOf(x, n * 2);
            }
            t[n] = time;
            u[n] = power;
            v[n] = volts;
            x[n] = position;
            n++;
        }

        int end(int run) {
            return run + 1 < starts.size() ? starts.get(run + 1) : n;
        }

        /** The volts sent since the run began, added up over time, for each entry. */
        double[] voltSeconds;

        /**
         * True for entries next to a pause. A hub sometimes stops for a moment, and then a reading and its
         * time can be far apart, which looks like a sudden jump in speed.
         */
        boolean[] nearPause;

        /** Works out the two lists above, once the driving is over. */
        void close() {
            voltSeconds = new double[n];
            nearPause = new boolean[n];
            double[] loops = new double[n];
            int count = 0;
            for (int run = 0; run < starts.size(); run++) {
                for (int i = starts.get(run) + 1; i < end(run); i++) {
                    loops[count++] = t[i] - t[i - 1];
                    voltSeconds[i] = voltSeconds[i - 1] + u[i - 1] * v[i - 1] * (t[i] - t[i - 1]);
                }
            }
            if (count == 0) return;
            Arrays.sort(loops, 0, count);
            double pause = Math.max(0.025, 2.5 * loops[count / 2]);
            for (int i = 1; i < n; i++) {
                if (t[i] - t[i - 1] < pause) continue;
                for (int k = i - 1; k <= Math.min(n - 1, i + 1); k++) nearPause[k] = true;
            }
        }

        /** The volts added up at any time from entry {@code i} until the next one. */
        double voltSecondsAt(int i, double time) {
            return voltSeconds[i] + u[i] * v[i] * Math.max(0, time - t[i]);
        }
    }

    private PodCalibration pods() {
        return new PodCalibration(forwardLeft, rightLeft, strafeForward, forwardReversed, rightReversed, strafeReversed);
    }

    private void solve() {
        double[] scale = {1, 1, 12}; // so that slow turning counts like slow driving
        double[] grip = new double[3];
        double[] brake = new double[3];
        for (int a = 0; a < 3; a++) {
            logs[a].close();
            grip[a] = topAcceleration(logs[a], false);
            brake[a] = Math.max(grip[a], topAcceleration(logs[a], true));
        }
        // The delay is the same for all three, so choose the one that explains all of them best.
        double bestDelay = 0.03, bestScore = Double.MAX_VALUE;
        for (double delay = 0; delay <= 0.1001; delay += 0.002) {
            double score = 0;
            for (int a = 0; a < 3; a++) {
                double[] fit = fit(logs[a], delay, grip[a], scale[a]);
                score += fit == null ? 1e6 : fit[3];
            }
            if (score < bestScore) {
                bestScore = score;
                bestDelay = delay;
            }
        }
        double[][] fits = new double[3][];
        for (int a = 0; a < 3; a++) {
            fits[a] = fit(logs[a], bestDelay, grip[a], scale[a]);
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
        result = robot.calibration().withDrive(motorReversed, pods(), model);
    }

    /** Speed at an entry, from the ones before and after it. Very quick loops need to look a little further. */
    private static double speedAt(Log d, int i, int from, int to) {
        int a = Math.max(from, i - 1), b = Math.min(to - 1, i + 1);
        while (a > from && d.t[i] - d.t[a] < 0.004) a--;
        while (b < to - 1 && d.t[b] - d.t[i] < 0.004) b++;
        return (d.x[b] - d.x[a]) / Math.max(1e-6, d.t[b] - d.t[a]);
    }

    /** The hardest speeding up or braking seen, averaged over a short window so noise does not count. */
    private static double topAcceleration(Log d, boolean braking) {
        List<Double> all = new ArrayList<>();
        for (int run = 0; run < d.starts.size(); run++) {
            int from = d.starts.get(run), to = d.end(run);
            int j = from;
            for (int i = from + 1; i < to - 1; i++) {
                while (j < to - 1 && d.t[j] - d.t[i] < 0.07) j++;
                if (d.t[j] - d.t[i] < 0.06) break;
                if (d.nearPause[i] || d.nearPause[j]) continue;
                double before = speedAt(d, i, from, to), after = speedAt(d, j, from, to);
                if (Math.abs(after) < Math.abs(before) != braking) continue;
                all.add(Math.abs(after - before) / (d.t[j] - d.t[i]));
            }
        }
        if (all.isEmpty()) return 1;
        Double[] sorted = all.toArray(new Double[0]);
        Arrays.sort(sorted);
        return sorted[(int) (sorted.length * 0.985)];
    }

    /**
     * Fits volts = kS sign(v) + kV v + kA a. Averages over short windows, so it never has to
     * differentiate a noisy speed twice.
     *
     * @return kS, kV, kA and the mean squared error in volts, or null if there is too little data
     */
    private static double[] fit(Log d, double delay, double grip, double scale) {
        double[][] m = new double[3][4];
        double[] solution = null;
        double error = 0;
        for (int pass = 0; pass < 2; pass++) {
            int used = 0;
            error = 0;
            for (int run = 0; run < d.starts.size(); run++) {
                int from = d.starts.get(run), to = d.end(run);
                int j = from, a0 = from, b0 = from;
                for (int i = from + 1; i < to - 1; i++) {
                    while (j < to - 1 && d.t[j] - d.t[i] < 0.05) j++;
                    double span = d.t[j] - d.t[i];
                    if (span < 0.045) break;
                    if (d.nearPause[i] || d.nearPause[j]) continue;
                    // The commands that were in force from t[i] to t[j], given that they arrive late.
                    double t0 = d.t[i] - delay, t1 = d.t[j] - delay;
                    while (a0 + 1 < to && d.t[a0 + 1] <= t0) a0++;
                    while (b0 + 1 < to && d.t[b0 + 1] <= t1) b0++;
                    double v0 = speedAt(d, i, from, to), v1 = speedAt(d, j, from, to);
                    double speed = (d.x[j] - d.x[i]) / span, accel = (v1 - v0) / span;
                    if (Math.abs(speed) * scale < 5 || v0 * v1 <= 0) continue;
                    // Slipping tires hide what the motors are doing.
                    if (Math.abs(accel) > 0.72 * grip) continue;
                    double applied = (d.voltSecondsAt(b0, t1) - d.voltSecondsAt(a0, t0)) / span;
                    double s = Math.signum(speed);
                    double[] row = {s, speed, accel};
                    if (pass == 0) {
                        for (int a = 0; a < 3; a++) {
                            for (int b = 0; b < 3; b++) m[a][b] += row[a] * row[b];
                            m[a][3] += row[a] * applied;
                        }
                    } else {
                        double miss = applied - solution[0] * s - solution[1] * speed - solution[2] * accel;
                        error += miss * miss;
                    }
                    used++;
                }
            }
            if (used < 25) return null;
            if (pass == 0) {
                solution = solve3(m);
                if (solution == null) return null;
            } else {
                error /= used;
            }
        }
        return new double[] {solution[0], solution[1], solution[2], error};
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
        out.add(String.format(Locale.US, "Reaction time: %.0f ms", model.latency * 1000));
        out.add(String.format(Locale.US, "Test path: strayed %.2f in at most, stopped %.2f in from the end",
                testError, testEnd));
        out.addAll(notes);
        return out;
    }
}
