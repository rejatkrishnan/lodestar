package io.github.rejatkrishnan.lodestar.tuning;

import io.github.rejatkrishnan.lodestar.Lodestar;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.Words;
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
import io.github.rejatkrishnan.lodestar.hardware.Hub;
import io.github.rejatkrishnan.lodestar.hardware.Level;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.localization.DriveWheels;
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
import java.util.function.DoubleSupplier;

/**
 * Measures everything the controller needs to know about a robot, by driving it for about a minute.
 *
 * <ol>
 *   <li>Turns each wheel alone and watches the gyro and the odometry wheels, to learn which motors are reversed, and which motor turns
 *       which wheel.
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
 * <p>Without odometry wheels, the encoders of the drive motors take their place. Nothing on the robot can tell how far it goes while
 * they count, so then it drives 3 feet ahead and 3 feet to the left, and somebody has to measure that, see {@link #question}. For a
 * robot with an OTOS, 3 feet ahead are enough. But then it also turns around a few times, and somebody has to line it up with the tape
 * again, because the gyro of an OTOS counts up to a few percent too much or too little.
 *
 * <p>If the motors have other names than Robot.java says, it goes on with the right ones, and only asks twice which way it has just gone.
 * Without odometry wheels, or with an OTOS, it can't sort them out, and says what is wrong.
 *
 * <p>A strip 3 tiles long and 2 tiles wide is enough, if the robot starts in the middle of it and looks along it. To measure how it
 * slides to the side, the robot turns first, so that it slides along the strip, too. The "Lodestar 1: Auto Tune" OpMode runs this on
 * a robot, and the simulator runs the same code.
 */
public final class AutoTuner {
    private static final double BACK_UP = 5; // inches from the edge that a test run begins
    private static final double ROOM = 38; // inches a test run may use, including braking
    private static final double SIDE = 9; // inches to the side of the start where every test run ends
    private static final double ASTRAY = 6; // inches to the side of the start where no test run begins
    private static final double SIDEWAYS = -Math.PI / 2; // to slide left along the strip, the robot faces this way
    private static final double MOST_SLANT = Math.toRadians(10); // a test run goes this far off the strip's direction
    private static final double TEST_FROM_X = -18, TEST_FROM_Y = -8; // where the test path begins
    private static final double TAPE = 16; // inches in front of the start, and behind it, where a distance to measure begins and ends
    private static final double LOOK = 9; // inches ahead, or to the left. After that an OTOS knows which way that is
    static final int TURNS = 5; // after so many turns the gyro of an OTOS is off by enough to see it
    private static final double SUSPICIOUS = 0.06; // by so much more or less than an inch no inch of an OTOS should be
    private static final double MOST_OFF = 0.08; // by this share of them at most, which are 144 degrees
    private static final double BESIDE_TAPE = 5; // inches in front of the tape where the robot turns, so that its wheels do not touch it
    private static final double WORST_FIT = 2.5; // volts
    private static final double NONSENSE = -0.5; // volts of friction. A little less than 0 only means that it was not measured exactly
    private static final double MIRRORED = 0.3; // see Recording. At most 0.24 with the right motor names, and at least 0.36 with others
    // How far the robot leans, in degrees. With all its wheels on the floor it is less than 3.
    private static final double LIFTED = 3, DOWN = 1.5, TIPPED = 45;
    private static final double SPARE = 1.15; // the test runs push this much harder than Lodestar will later
    private static final double SLOW = 0.4; // the power of the slowest runs is less than this
    private static final double ARRIVED = 0.06, LAUNCHES = 0.25; // from when to when in a run all motors push hard, in seconds

    /**
     * A robot that moves slower than so many in/s shows little of what its motors do. When it creeps like that in both of its slowest
     * runs, there are two more with so much more power, and two more again if it still creeps.
     */
    private static final double CREEPS = 10, MORE_POWER = 0.15;

    private static final double HOLDS = 150; // the wheels of nearly every robot hold a push of so many in/s^2 on clean tiles
    private static final double BRAKES = 1.8; // wheels that brake usually hold so many times better than wheels that speed up
    private static final String[] WHEELS = {"front left", "front right", "back left", "back right"};

    /** An encoder of a drive motor that counts less than this while its wheel turns the robot isn't plugged in. */
    private static final double FEW_TICKS = 8;

    /** From the middle of a robot to its drive wheels, along the way they roll when it turns, as a share of its length and width. */
    private static final double ARM = 0.37;

    /** How far mecanum wheels usually slide to the side, compared with how far they drive ahead. */
    private static final double SLIDES = 0.87;

    /**
     * Driving ahead takes no more than so many times the volts of turning or sliding, and sliding no more than so many times those of
     * turning. For 240 different robots it was 1.3 and 1.6 at most, and with two motor names swapped 2.2 and 2.7 at least.
     */
    private static final double FIGHTS_AHEAD = 1.7, FIGHTS_ASIDE = 2.1;

    private final LodestarRobot robot;
    private final RobotHardware hardware;
    private final List<Hub> hubs;
    private final Odometry odometry;
    private Drivetrain wheels;
    private MotorCheck motors;
    private final Clock clock;
    private final Level level;

    private final List<Step> steps = new ArrayList<>();
    private int index = -1;
    private Step step;
    private final double edge; // inches from the start where every test run ends
    private double stepStarted;
    private String problem;
    private boolean finished;

    // Results so far.
    private String[] names; // of the four drive motors, each at the wheel that it turns
    private final MotorOrder order = new MotorOrder();
    private boolean asksForWay; // they had other names, so somebody has to say which way the robot goes
    private double[] turnedBy = new double[4]; // which way the robot turned when each of them turned its wheel alone
    private final int firstDrive; // the step after that
    private final boolean[] motorReversed = new boolean[4];
    private boolean forwardReversed, rightReversed, strafeReversed;
    private double forwardLeft, rightLeft, strafeForward;
    private final OtosFit otos; // what is known by now about an OTOS, or null if there is none
    private double turnScale = 1; // how far the robot really turns for each degree that the gyro of an OTOS counts
    private boolean keepsScales; // somebody has said that these numbers from the last time are still right
    private DriveWheels driveWheels; // what is known by now about how they count, or null if there are odometry wheels
    private final double[][] counted = new double[4][]; // by all four encoders, while each wheel turned alone
    private DoubleSupplier[] encoders; // of the drive motors, for the day when the odometry wheels fail, or null
    private final double[] ticksBefore = new double[4]; // what they had counted when this step began
    private double forwardBefore, strafeBefore, headingBefore;
    private final List<double[]> steadyDrives = new ArrayList<>(); // how far the odometry wheels rolled, and what the encoders counted
    private DriveWheels standIn; // how they count, or null
    private DriveModel model;
    private double quickestAhead; // speed of the last run ahead, to the left or counter-clockwise, in in/s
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
    private double[] ticks; // of the drive wheels, or null if there are odometry wheels
    private boolean twoForward;
    private double headingGoal;
    private double lean; // in degrees
    private boolean watching;

    // Where the robot is, measured from where tuning began. The readings are kept until it is known how the wheels
    // count, and then played through it from the beginning.
    private WheelOdometry tracker;
    private double trackTime;
    private List<Reading> history = new ArrayList<>();
    private Reading latest;
    private double crept; // how far the gyro of an OTOS has turned while the robot stood still and waited for an answer
    private Question question;
    private Reading askedAt;
    private Pose trulyAtTape; // in the simulator
    private Reading atTape;

    private final Recording[] logs = {new Recording(), new Recording(), new Recording()}; // forward, left, turn

    /** What the wheels and the gyro said at some moment. */
    private static final class Reading {
        final double time, forward, strafe, heading;
        final double[] ticks;

        Reading(double time, Odometry.RawPods raw, double crept) {
            this.time = time;
            forward = raw.forward;
            strafe = raw.strafe;
            heading = raw.heading - crept;
            ticks = raw.ticks == null ? null : raw.ticks.clone();
        }
    }

    /** @param robot a robot that has been connected, so its hardware is ready */
    public AutoTuner(LodestarRobot robot) {
        this.robot = robot;
        hardware = robot.hardware();
        hubs = hardware.hubs();
        for (Hub hub : hubs) hub.isFineNow(); // whatever has happened before
        odometry = robot.drive.odometry();
        if (odometry.raw() == null) {
            throw new IllegalStateException("This kind of odometry cannot be tuned automatically.");
        }
        // Start from zero, so that the readings below are exactly what the encoders count.
        odometry.calibrate(PodCalibration.none());
        twoForward = !Double.isNaN(odometry.raw().forwardRight);
        if (odometry.raw().ticks != null) driveWheels = DriveWheels.untuned();
        otos = odometry.raw().optical ? new OtosFit() : null;
        names = robot.motorNames();
        encoders = driveWheels == null ? hardware.driveTicks(names) : null;
        clock = hardware.clock();
        wheels = hardware.drivetrain(names, new boolean[4]);
        motors = new MotorCheck(wheels);
        hardware.readVoltageOften(true);
        level = hardware.level();
        robot.tuning().staysDownUpTo(Double.POSITIVE_INFINITY); // that is measured again
        hardestPush = robot.tuning().hardestPush();
        now = clock.seconds();
        // Without odometry wheels it is less sure where it is, so it does less and stays further away from the ends of the strip.
        edge = driveWheels == null ? 23 : 20;

        steps.add(new Rest("Checking the gyro", 0.6, this::checkStill));
        for (int i = 0; i < 4; i++) steps.add(new Pulse(i));
        firstDrive = steps.size();
        planDrives();
    }

    /** Everything after the wheels have turned one by one. */
    private void planDrives() {
        double[] levels = driveWheels == null ? new double[] {0.30, 0.55, 1.0} : new double[] {0.30, 0.8};
        if (driveWheels != null) {
            steps.add(new Rest("Checking the encoders", 0, this::checkEncoders));
            steps.add(new Spin());
            steps.add(new GoTo(-TAPE, 0, 0));
            steps.add(new MeasureWheels(true));
            steps.add(new GoTo(TAPE, 0, Math.PI / 2));
            steps.add(new MeasureWheels(false));
        } else if (otos != null) {
            steps.add(new Look(true));
            steps.add(new Look(false));
            steps.add(new GoTo(-TAPE, 0, 0));
            steps.add(new MeasureOtos());
            steps.add(new GoTo(BESIDE_TAPE - TAPE, 0, 0));
            steps.add(new Spin());
            steps.add(new GoTo(-TAPE, 0, 0));
            steps.add(new LineUp());
        } else {
            steps.add(new Direction(true));
            steps.add(new Direction(false));
            steps.add(new Spin());
        }
        steps.add(new GoTo(BACK_UP - edge, 0, 0));
        for (double level : levels) {
            for (int way = 1; way >= -1; way -= 2) steps.add(new Run(0, level * way, false));
        }
        steps.add(new GoTo(BACK_UP - edge, 0, SIDEWAYS));
        for (double level : levels) {
            for (int way = 1; way >= -1; way -= 2) steps.add(new Run(1, level * way, false));
        }
        steps.add(new GoTo(0, 0, SIDEWAYS));
        for (double level : levels) {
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
        String fault = Hub.fault(hubs);
        // Whatever begins to count from zero in the middle of this spoils all that has been measured.
        if (fault == null && odometry.restarted()) fault = "The odometry had no power for a moment. Check its cable.";
        if (fault == null && odometry.readFailed()) {
            // Nothing new to learn from. The motors go on as they were, but not for long.
            if (clock.seconds() - now < PathFollower.BLIND_AFTER) return false;
            fault = odometry.problem();
            if (fault == null) fault = "The odometry stopped sending readings. Check its cables.";
        }
        if (fault != null) {
            fail(fault.replace(Odometry.MAY_BE_OFF, "") + " Then tune again.");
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
            Recording d = logs[a];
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
        if (encoders != null) lookAtEncoders();
        step = steps.get(++index);
        restartClock();
        step.begin();
    }

    /** Remembers how far the odometry wheels rolled in this step, and what the encoders of the drive motors counted in the meantime. */
    private void lookAtEncoders() {
        Odometry.RawPods raw = odometry.raw();
        double[] drive = {raw.forward - forwardBefore, raw.strafe - strafeBefore, h - headingBefore, 0, 0, 0, 0};
        for (int i = 0; i < 4; i++) {
            double counts = encoders[i].getAsDouble();
            drive[3 + i] = counts - ticksBefore[i];
            ticksBefore[i] = counts;
        }
        forwardBefore = raw.forward;
        strafeBefore = raw.strafe;
        headingBefore = h;
        if (step != null && step.isSteady()) steadyDrives.add(drive);
    }

    /** Works out how the encoders of the drive motors count, now that it is known where the odometry wheels are. */
    private void understandEncoders() {
        EncoderFit fit = new EncoderFit();
        for (double[] drive : steadyDrives) {
            double ahead = ahead(drive[0], drive[1]) + forwardLeft * drive[2];
            double left = left(drive[0], drive[1]) - strafeForward * drive[2];
            fit.add(ahead, left, drive[2], Arrays.copyOfRange(drive, 3, 7));
        }
        standIn = fit.result();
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
        Reading reading = new Reading(now, raw, crept);
        understand(reading);
        r = twoForward ? raw.forwardRight * (rightReversed ? -1 : 1) : 0;
        if (watching) lean = level.lean();
        if (lean > TIPPED) {
            fail("The robot tipped over. Move its heavy parts lower, or " + Words.code("set tuning().maxAcceleration = 100 in ",
                    "put lodestar.MyRobot.maxAcceleration with 100 into ") + Words.robot() + ", and tune again.");
        }
        if (tracker != null) tracker.update();
        if (history != null && (question == null || question.linesUp())) history.add(reading);
    }

    /** Takes in a reading, going by what is known by now about how the wheels count. */
    private void understand(Reading reading) {
        latest = reading;
        trackTime = reading.time;
        h = turnScale * reading.heading;
        ticks = reading.ticks;
        f = driveWheels != null ? driveWheels.ahead(ticks) : ahead(reading.forward, reading.strafe);
        l = driveWheels != null ? driveWheels.left(ticks) : left(reading.forward, reading.strafe);
    }

    /** How far the odometry has moved ahead when it says this. */
    private double ahead(double forward, double strafe) {
        return otos != null ? otos.ahead(forward, strafe) : forward * (forwardReversed ? -1 : 1);
    }

    /** How far it has moved to the left then. */
    private double left(double forward, double strafe) {
        return otos != null ? otos.left(forward, strafe) : strafe * (strafeReversed ? -1 : 1);
    }

    /** More is known now about the OTOS. */
    private void understandOtos() {
        otos.solve();
        // It has compared how the sensor moves with how the gyro turns. The robot itself turns a little more than that, or less.
        forwardLeft = otos.placeLeft() / turnScale;
        strafeForward = otos.placeForward() / turnScale;
        startTracking();
    }

    /** What the robot needs to know before it can go on. It stands still until somebody has answered. */
    private void ask(Question next) {
        wheels.setPowers(0, 0, 0, 0);
        question = next;
        askedAt = latest;
    }

    private void answered() {
        question = null;
        if (otos == null) return;
        // It has not turned in the meantime, whatever its gyro says, unless somebody has bumped into it.
        if (Math.hypot(latest.forward - askedAt.forward, latest.strafe - askedAt.strafe) < 0.1) crept += latest.heading - askedAt.heading;
        else history.add(latest);
        startTracking();
    }

    /** Works out where the robot is now, from all the readings since tuning began. */
    private void startTracking() {
        tracker = WheelOdometry.twoWheels(() -> f, () -> l, () -> h,
                new PodCalibration(forwardLeft, 0, strafeForward, false, false, false), () -> trackTime);
        for (Reading past : history) {
            understand(past);
            tracker.update();
        }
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

        /** True if all wheels roll along in this step, and hardly slip. */
        boolean isSteady() {
            return false;
        }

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
        double startHeading, startForward, startStrafe, power, way, backSince, farthest;
        double drew; // the most that the motor drew this way, in amps, or NaN if nobody has asked yet
        double[] startTicks;

        Pulse(int wheel) {
            super("Turning the " + WHEELS[wheel] + " wheel");
            this.wheel = wheel;
        }

        @Override
        void begin() {
            startHeading = h;
            startForward = f;
            startStrafe = l;
            startTicks = ticks;
            power = 0;
            way = 0;
            farthest = 0;
            drew = Double.NaN;
        }

        @Override
        boolean run() {
            double turned = h - startHeading;
            if (way == 0) {
                // Push harder until the robot clearly moves, so this works on light and heavy robots.
                if (elapsed() < 1.2 && Math.abs(turned) < Math.toRadians(5)) {
                    power = Math.min(1, 0.35 + elapsed() * 0.6);
                    push(power);
                    ask();
                    return false;
                }
                if (Math.abs(turned) < Math.toRadians(1.5)) {
                    fail("The " + WHEELS[wheel] + " motor (\"" + names[wheel]
                            + "\") did not move the robot. Check its cable and its name in the configuration.");
                    return true;
                }
                turnedBy[wheel] = turned;
                lookAtDirections();
                if (ticks != null) counted[wheel] = difference(ticks, startTicks);
                order.turned(wheel, f - startForward, l - startStrafe, turned);
                way = Math.signum(turned);
                backSince = now;
                motors.works(wheel, drew, true);
                drew = Double.NaN;
            }
            farthest = Math.max(farthest, turned * way);
            // Back again, so that the robot stays where it was put.
            if (Double.isNaN(quietAt) && turned * way > Math.toRadians(2) && now - backSince < 0.6) {
                push(-power);
                if (now - backSince > ARRIVED) ask();
                return false;
            }
            wheels.setPowers(0, 0, 0, 0);
            // Its cable may have come off since it turned the robot.
            boolean cameBack = farthest - turned * way > Math.toRadians(1);
            if (Double.isNaN(quietAt) && !motors.works(wheel, drew, cameBack)) return failBecauseOfMotor(wheel);
            stillSince(0.25);
            if (!quiet()) return false;
            if (wheel == 3 && driveWheels == null && otos == null) sortNames();
            return true;
        }

        private void push(double power) {
            double[] p = new double[4];
            p[wheel] = power;
            wheels.setPowers(p[0], p[1], p[2], p[3]);
        }

        private void ask() {
            double amps = motors.amps(wheel);
            drew = drew > amps ? drew : amps;
        }
    }

    /** Each drive wheel has turned alone now. If that doesn't fit the names of the motors, the robot goes on with other ones. */
    private void sortNames() {
        int[] found = order.find();
        if (found == null) return;
        asksForWay = true;
        rename(found);
    }

    /** The motors turn other wheels than their names say. */
    private void rename(int... order) {
        String[] before = names;
        double[] turned = turnedBy;
        names = new String[4];
        turnedBy = new double[4];
        for (int i = 0; i < 4; i++) {
            names[i] = before[order[i]];
            turnedBy[i] = turned[order[i]];
        }
        wheels = hardware.drivetrain(names, new boolean[4]);
        motors = new MotorCheck(wheels, motors, order);
        encoders = hardware.driveTicks(names);
        lookAtDirections();
    }

    /** A left wheel that drives forward turns the robot clockwise, and a right one the other way. */
    private void lookAtDirections() {
        for (int i = 0; i < 4; i++) motorReversed[i] = (turnedBy[i] > 0) == (i == 0 || i == 2);
    }

    /**
     * The test path has shown that the robot drives like in a mirror: left and right have each other's names, or front and back. So it
     * measures everything once more, and somebody has to say which way it goes.
     */
    private void startOver() {
        asksForWay = true;
        steps.add(new GoTo(0, 0, 0));
        steps.add(new Rest("Starting again", 0.2, () -> {
            steps.subList(firstDrive, steps.size()).clear();
            planDrives();
            index = firstDrive - 1;
            for (int i = 0; i < 3; i++) logs[i] = new Recording();
            steadyDrives.clear();
            history = new ArrayList<>();
            tracker = null;
            standIn = null;
            model = null;
            result = null;
            odometry.calibrate(PodCalibration.none());
            odometry.update();
            restartClock();
        }));
    }

    private static double[] difference(double[] now, double[] before) {
        double[] d = new double[now.length];
        for (int i = 0; i < d.length; i++) d[i] = now[i] - before[i];
        return d;
    }

    /** Each drive wheel has turned alone now, so it is clear which encoder belongs to it and which way that one counts. */
    private void checkEncoders() {
        boolean[] reversed = new boolean[4];
        for (int i = 0; i < 4; i++) {
            double most = 0;
            for (int turning = 0; turning < 4; turning++) most = Math.max(most, Math.abs(counted[turning][i]));
            if (most < FEW_TICKS) {
                fail("The encoder of the " + WHEELS[i] + " motor (\"" + names[i] + "\") does not count. Check its thin"
                        + " cable. It has to be in the encoder port with the same number as the motor.");
                return;
            }
        }
        for (int i = 0; i < 4; i++) {
            int its = i;
            for (int k = 0; k < 4; k++) if (Math.abs(counted[i][k]) > Math.abs(counted[i][its])) its = k;
            if (its != i) {
                fail("When the " + WHEELS[i] + " wheel turned, the encoder of the " + WHEELS[its] + " motor counted. Swap the thin"
                        + " encoder cables of those two motors, and tune again.");
                return;
            }
            // It rolled forward unless its motor is reversed.
            reversed[i] = counted[i][i] > 0 == motorReversed[i];
        }
        driveWheels = new DriveWheels(reversed, driveWheels.ahead, driveWheels.sideways, driveWheels.turning);
    }

    /** The power of a robot that took off so many seconds ago, so that it does not jerk. */
    private static double gently(double since) {
        return Math.min(0.5, 0.25 + 0.3 * since);
    }

    private void failBecauseItSpun(boolean ahead) {
        fail("The robot spun instead of driving " + (ahead ? "forward" : "left") + ". " + (otos != null ? "Two drive motors have each other's"
                + " names. Check" : "Seen from above, the rollers of its four wheels have to form an X. If they do, check") + " the four motor"
                + " names in " + Words.robot() + ".");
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
        Pose trulyFrom; // in the simulator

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
            trulyFrom = hardware.truePose();
        }

        @Override
        boolean run() {
            double df = f - f0, dr = r - r0, dl = l - l0;
            if (decided) {
                if (question != null) {
                    hear();
                    return problem != null;
                }
                double back = now - backSince, away = forward ? df : dl;
                if (back < 0) return false;
                if (Double.isNaN(quietAt) && Math.abs(away) > 1.5 && back < 1) {
                    push(-Math.signum(away) * gently(back));
                    return false;
                }
                wheels.setPowers(0, 0, 0, 0);
                stillSince(0.25);
                return quiet();
            }
            double moved = Math.abs(forward ? df : dl);
            if (elapsed() < 1.5 && moved < (asksForWay ? 6 : 3)) { // further if somebody has to see it
                push(gently(elapsed()));
                return false;
            }
            wheels.setPowers(0, 0, 0, 0);
            if (Math.abs(h - headingGoal) > Math.toRadians(22)) {
                failBecauseItSpun(forward);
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
            if (asksForWay) ask(Question.whichWay(forward));
            return false;
        }

        /** Somebody has to say which way the robot really went. */
        private void hear() {
            Pose truly = hardware.truePose();
            if (truly != null) {
                Pose moved = truly.relativeTo(trulyFrom);
                question.answer(Math.abs(moved.x) > Math.abs(moved.y) ? moved.x > 0 ? Question.Way.AHEAD : Question.Way.BACK
                        : moved.y > 0 ? Question.Way.LEFT : Question.Way.RIGHT);
            }
            if (!question.isAnswered()) return;
            Question.Way way = question.way();
            answered();
            backSince = now + 0.2;
            if (forward && way != Question.Way.AHEAD && way != Question.Way.BACK) {
                fail("The two kinds of odometry wheels are mixed up. " + (robot.odometryKind().equals("Pinpoint")
                        ? "The one that rolls when the robot drives ahead belongs into the Pinpoint's X port, and the other one into its Y"
                                + " port. Swap their plugs, and tune again."
                        : "Swap the names of the forward and the strafe wheel in " + Words.robot() + ", or their plugs, and tune again."));
            } else if (way == Question.Way.BACK) {
                rename(1, 0, 3, 2);
                forwardReversed ^= true;
                rightReversed ^= true;
                f0 = -f0;
                r0 = -r0;
            } else if (way == Question.Way.RIGHT) {
                rename(2, 3, 0, 1);
                strafeReversed ^= true;
                l0 = -l0;
            }
        }

        private void push(double power) {
            drive(forward ? power : 0, forward ? 0 : power, within(0.25, 1.2 * (headingGoal - h)));
        }
    }

    /**
     * Drives a little way ahead or slides to the left, and back. An OTOS says how far it has moved along its own two axes, so that shows
     * which way it looks.
     */
    private final class Look extends Step {
        final boolean ahead;
        Reading from, far, rests;
        double backSince = Double.NaN;
        boolean stopped, isBack;

        Look(boolean ahead) {
            super(ahead ? "Driving FORWARD a little" : "Sliding LEFT a little");
            this.ahead = ahead;
        }

        @Override
        void begin() {
            from = latest;
            headingGoal = h;
        }

        @Override
        boolean run() {
            double moved = Math.hypot(latest.forward - from.forward, latest.strafe - from.strafe);
            if (far == null) {
                if (!stopped && elapsed() < 2 && moved < LOOK) {
                    push(gently(elapsed()));
                    return false;
                }
                stopped = true;
                wheels.setPowers(0, 0, 0, 0);
                if (!rests()) return false; // the wheels of a tall robot could lift otherwise
                if (Math.abs(h - headingGoal) > Math.toRadians(22)) {
                    failBecauseItSpun(ahead);
                    return true;
                }
                if (moved < 0.5 * LOOK) {
                    fail("The OTOS did not see the robot " + (ahead ? "drive forward" : "slide to the left") + ". If the robot moved, check"
                            + " that the OTOS sits 10 mm above the tiles and that its lens is clean. If it did not move, two drive motors"
                            + " have each other's names.");
                    return true;
                }
                far = latest;
                backSince = now;
                return false;
            }
            if (!isBack && moved > 2 && now - backSince < 2) {
                push(-gently(now - backSince));
                return false;
            }
            isBack = true;
            wheels.setPowers(0, 0, 0, 0);
            if (!rests()) return false;
            // Both ways count.
            double a = 2 * far.forward - from.forward - latest.forward, b = 2 * far.strafe - from.strafe - latest.strafe;
            otos.moved(ahead, a, b, 2 * far.heading - from.heading - latest.heading);
            if (ahead) return true;
            understandOtos();
            if (!otos.leftIsLeft()) failBecauseOfWheels("The robot did not slide to its left.");
            return true;
        }

        private void push(double power) {
            drive(ahead ? power : 0, ahead ? 0 : power, within(0.25, 1.2 * (headingGoal - h)));
            rests = null;
        }

        /** True once the robot really stands still. Some roll on for a while. */
        private boolean rests() {
            if (rests == null || Math.hypot(latest.forward - rests.forward, latest.strafe - rests.strafe) > 0.03
                    || Math.abs(latest.heading - rests.heading) > 0.003) {
                rests = latest;
            }
            return now - rests.time > 0.15;
        }
    }

    /** Spins one way and back. How far each odometry wheel rolls says how far it is from the center. */
    private final class Spin extends Step {
        double h0, turnTo, before, rate, push;
        int stage;
        // Sums for fitting inches rolled against radians turned, and for the drive wheels what they counted.
        double lastF, lastR, lastL, lastH, lastT;
        double hh, hf, hr, hl, ht;
        Reading marked;

        Spin() {
            super(driveWheels != null ? "Spinning to see how its wheels count"
                    : otos != null ? "Spinning to find the OTOS" : "Spinning to find the odometry wheels");
        }

        /** To see how much the gyro of an OTOS counts too much, it has to turn far, and not back again. */
        private boolean goesOn() {
            return otos != null && !keepsScales;
        }

        @Override
        void begin() {
            h0 = h;
            stage = 0;
            turnTo = h0 + (goesOn() ? TURNS : 2) * 2 * Math.PI;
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
            lastT = turned();
            marked = latest;
        }

        private double turned() {
            return driveWheels == null ? 0 : driveWheels.turned(ticks);
        }

        @Override
        boolean run() {
            if (elapsed() > (goesOn() ? 40 : 25)) {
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
                    ht += dh * (turned() - lastT);
                    if (otos != null) {
                        otos.spun(latest.forward - marked.forward, latest.strafe - marked.strafe, latest.heading - marked.heading);
                    }
                    mark();
                    stage = goesOn() ? 2 : stage + 1;
                    push = 0.2;
                    turnTo = h0;
                }
                return false;
            }
            wheels.setPowers(0, 0, 0, 0);
            if (driveWheels != null) {
                // The middle of the four wheels is what counts. How far it goes is only a guess, until it has been measured.
                double turning = ht / hh, ahead = ARM * (robot.length() + robot.width()) / turning;
                if (tracker == null) use(new DriveWheels(driveWheels.reversed, ahead, SLIDES * ahead, turning));
                stillSince(0.35);
                return quiet();
            }
            if (otos != null) {
                stillSince(0.35);
                if (!quiet()) return false;
                understandOtos();
                if (keepsScales) history = null;
                if (Math.hypot(forwardLeft, strafeForward) > 14) {
                    fail(String.format(Locale.US, "The OTOS seems to be %.0f inches from the center, which is too far. Check that it sits"
                            + " 10 mm above the tiles and that its lens is clean.", Math.hypot(forwardLeft, strafeForward)));
                }
                return true;
            }
            forwardLeft = -hf / hh;
            rightLeft = -hr / hh;
            strafeForward = hl / hh;
            if (Math.abs(forwardLeft) > 14 || Math.abs(strafeForward) > 14 || Math.abs(rightLeft) > 14) {
                fail(String.format(Locale.US,
                        "The odometry wheels seem to be %.0f and %.0f inches from the center, which is too far."
                                + " Check the odometry wheel type in %s.", forwardLeft, strafeForward, Words.robot()));
                return true;
            }
            if (twoForward && Math.abs(forwardLeft - rightLeft) < 3) {
                fail("The two forward odometry wheels seem to be in the same place. Check that they are not swapped"
                        + " with the strafe wheel.");
                return true;
            }
            if (tracker == null) {
                startTracking();
                history = null;
            }
            stillSince(0.35);
            return quiet();
        }
    }

    /** More is known now about how the drive wheels count. */
    private void use(DriveWheels known) {
        driveWheels = known;
        startTracking();
    }

    /** Puts down a strip of tape, drives 3 feet away from it, and asks somebody with a tape measure how far that really was. */
    private abstract class Measure extends Step {
        final boolean ahead;
        GoTo drive;
        Question asked;
        Reading from;

        Measure(boolean ahead) {
            super(ahead ? "Driving 3 feet AHEAD" : "Sliding 3 feet to the LEFT");
            this.ahead = ahead;
        }

        abstract Question putTape();

        abstract Question howFar(double inches);

        /** Nobody has to measure anything, because that has been done before and can still be right. */
        abstract void keep();

        /** How far it has come from there, as far as it knows. */
        abstract double rolled(Reading from);

        /** Learns from what somebody has measured. */
        abstract void learn(Reading from, double inches);

        /** The least and the most inches for each one that it thought it had moved. Anything else can't be. */
        abstract double[] possible();

        @Override
        void begin() {
            ask(asked = putTape());
        }

        @Override
        boolean run() {
            if (drive != null && question == null) {
                if (!drive.run()) return false;
                ask(asked = howFar(rolled(from)));
            }
            if (!asked.isAnswered() && hardware.truePose() != null) answer(hardware.truePose());
            if (!asked.isAnswered()) return false;
            answered();
            if (drive == null) {
                if (asked.isRefused()) {
                    keep();
                    return true;
                }
                from = latest;
                drive = ahead ? new GoTo(TAPE, 0, 0) : new GoTo(-TAPE, 0, Math.PI / 2);
                restartClock();
                drive.begin();
                return false;
            }
            double rolled = rolled(from), share = asked.inches() / rolled;
            if (asked.isRefused() || rolled < 0.7 * TAPE || !(share > possible()[0] && share < possible()[1])) {
                failBecauseOfWheels("The robot did not " + (ahead ? "drive ahead." : "slide to its left."));
            } else {
                learn(from, asked.inches());
            }
            return true;
        }

        /** Nobody has to measure anything in the simulator. This is as exact as a tape. */
        private void answer(Pose now) {
            Pose moved = drive == null ? null : now.relativeTo(trulyAtTape);
            if (drive == null) trulyAtTape = now;
            asked.answer(moved == null ? Double.NaN : Math.rint(10 * (ahead ? moved.x : moved.y)) / 10);
        }
    }

    /**
     * Says how far the robot goes while its drive wheels count. It depends on their size and on their motors, and to the side also on how
     * much the rollers give way.
     */
    private final class MeasureWheels extends Measure {
        MeasureWheels(boolean ahead) {
            super(ahead);
        }

        @Override
        Question putTape() {
            return Question.putTape(ahead, ahead && before() != null);
        }

        @Override
        Question howFar(double inches) {
            return Question.howFar(ahead, inches);
        }

        @Override
        void keep() {
            use(before());
            steps.subList(index + 1, index + 3).clear(); // the other one is known, too
            history = null;
        }

        @Override
        double rolled(Reading from) {
            return ahead ? f - driveWheels.ahead(from.ticks) : l - driveWheels.left(from.ticks);
        }

        @Override
        double[] possible() {
            // Nobody has told it the size of the wheels. Once it has driven ahead it knows that, so sliding can't differ as much. And
            // wheels that push against each other may not even turn.
            return ahead ? new double[] {0.4, 2.5} : new double[] {0.55, 1.6};
        }

        @Override
        void learn(Reading from, double inches) {
            double share = inches / rolled(from);
            double way = driveWheels.ahead * (ahead ? share : 1), side = ahead ? SLIDES * way : driveWheels.sideways * share;
            use(new DriveWheels(driveWheels.reversed, way, side, driveWheels.turning));
            if (!ahead) history = null;
        }

        /** What was measured when the robot was tuned the last time, unless its motors or wheels have changed since then. */
        private DriveWheels before() {
            DriveWheels last = robot.calibration().pods.driveWheels;
            if (!robot.calibration().tuned || last == null || Math.abs(last.turning / driveWheels.turning - 1) > 0.05) return null;
            return new DriveWheels(driveWheels.reversed, last.ahead, last.sideways, driveWheels.turning);
        }
    }

    /** Says how long the inches of an OTOS really are. That depends on the tiles, and on how high above them it sits. */
    private final class MeasureOtos extends Measure {
        MeasureOtos() {
            super(true);
        }

        @Override
        Question putTape() {
            RobotCalibration last = robot.calibration();
            return Question.putTapeForOtos(last.tuned && robot.odometryKind().equals(last.odometry));
        }

        @Override
        Question howFar(double inches) {
            return Question.howFarForOtos(inches);
        }

        @Override
        void keep() {
            otos.trust(robot.calibration().pods.scale);
            turnScale = robot.calibration().headingScale;
            keepsScales = true;
            understandOtos();
            steps.subList(index + 3, index + 5).clear(); // nobody has to line it up either
        }

        @Override
        double rolled(Reading from) {
            return Math.hypot(latest.forward - from.forward, latest.strafe - from.strafe);
        }

        @Override
        double[] possible() {
            return new double[] {0.75, 1.33};
        }

        @Override
        void learn(Reading from, double inches) {
            atTape = from;
            otos.measured(latest.forward - from.forward, latest.strafe - from.strafe, latest.heading - from.heading, inches);
            understandOtos();
        }
    }

    /**
     * Lets somebody turn the robot until it is in line with the tape again. It has then really turned a whole number of times since it was
     * in line with it before, and that shows how much the gyro counts too much.
     */
    private final class LineUp extends Step {
        GoTo turn;
        double turned;

        LineUp() {
            super("Lining up with the tape");
        }

        @Override
        void begin() {
            ask(Question.lineUp());
        }

        @Override
        boolean run() {
            if (turn != null && turn.run()) turn = null;
            if (question.degrees() != turned) {
                turned = question.degrees();
                turn = new GoTo(-TAPE, 0, Math.toRadians(turned));
                quietAt = Double.NaN;
                restartClock();
                turn.begin();
                return false;
            }
            double still = 0;
            if (hardware.truePose() != null) {
                // Nobody has to press the buttons in the simulator. This is as exact as a good pair of eyes.
                still = Math.toRadians(Math.rint(4 * Math.toDegrees(Angles.wrap(trulyAtTape.heading - hardware.truePose().heading))) / 4);
                question.answer(Double.NaN);
            }
            if (!question.isAnswered() || turn != null) return false;
            double counted = latest.heading - atTape.heading + still, real = 2 * Math.PI * TURNS;
            if (Math.abs(counted / real - 1) > MOST_OFF) {
                String why = String.format(Locale.US, "That can't be right, because the gyro would be %.0f degrees off then. The BACK edge"
                        + " has to be next to the tape.", Math.toDegrees(Math.abs(counted - real)));
                if (hardware.truePose() != null) fail(why);
                question.askAgain(why);
                return problem != null;
            }
            question = null;
            turnScale = real / counted;
            understandOtos();
            history = null;
            return true;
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
            if (driveWheels != null) gentle.goesByDriveWheels();
            gentle.staysDownUpTo(hardestPush);
            follower = new PathFollower(model == null ? DriveModel.untuned() : model, gentle);
            if (model == null) follower.goesByGuesses();
            follower.limitSpeed(28);
            follower.hold(place, now);
        }

        @Override
        boolean isSteady() {
            return true;
        }

        @Override
        boolean run() {
            if (model != null && hasDeadMotor(follower)) return true; // it needs the numbers to tell
            send(follower.update(now, clock.seconds(), tracker.pose(), tracker.velocity(), volts));
            follower.sent(sentAt, toWheels, volts);
            if (!follower.isDone() && elapsed() < 4) return false;
            wheels.setPowers(0, 0, 0, 0);
            stillSince(0.2);
            return quiet();
        }
    }

    /** Lets the robot find out whether one of its motors stopped working, as in a match, and gives up if so. */
    private boolean hasDeadMotor(PathFollower follower) {
        int asked = follower.motorToAsk(clock.seconds());
        if (asked >= 0) follower.draws(motors.amps(asked));
        return follower.deadMotor() >= 0 && failBecauseOfMotor(follower.deadMotor());
    }

    private boolean failBecauseOfMotor(int dead) {
        fail("The " + WHEELS[dead] + " motor (\"" + names[dead] + "\") stopped working. Check both ends of its cable, and that"
                + " its wheel sits tight. Then tune again.");
        return true;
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
        double brakeAt, liftedAt, lastX, lastSent, lastLean, quickest;
        double[] rough;

        Run(int axis, double power, boolean broughtBack) {
            super(new String[] {"Driving forward and back", "Sliding left and right", "Turning both ways"}[axis]
                    + ", power " + Math.round(Math.abs(power) * 100) + "%");
            this.axis = axis;
            this.power = power;
            this.broughtBack = broughtBack;
        }

        @Override
        boolean isSteady() {
            return Math.abs(power) < 0.6;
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
            double ahead = Math.max(12, edge - Math.signum(power) * p.x);
            double slant = Math.atan(-p.y / ahead) * Math.signum(power);
            headingGoal = h + Angles.wrap((axis == 1 ? SIDEWAYS : 0) + within(MOST_SLANT, slant) - p.heading);
        }

        /** Nothing holds the slowest runs back. They push no harder than the first steps did, and show how this robot answers to a push. */
        private boolean limited() {
            return axis != 2 && hardestPush < 1e5 && Math.abs(power) > SLOW;
        }

        /** kS, kV and kA from the runs so far in this direction. Good enough to go easy on a robot that tips. */
        private double[] roughly() {
            DriveModel typical = DriveModel.untuned();
            double[] found = null;
            if (logs[axis].starts.size() > 1) {
                logs[axis].close(0.6);
                logs[axis].look();
                found = logs[axis].fit(0.03, 1000, 1);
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
            steps.add(index + 1, new GoTo(Math.signum(power) * (BACK_UP - edge), 0, axis == 1 ? SIDEWAYS : 0));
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
            double braked = speed * speed / Math.min(260, 1.6 * hardestPush);
            double toEdge = edge - Math.signum(power) * p.x;
            double left = Math.min(ROOM - 2 - Math.abs(x), toEdge) - lag;
            boolean full = axis != 2 && braked > left;
            boolean far = axis == 2 ? Math.abs(x) > 5.5 : full || !fast && 0.25 * speed > left;
            // A robot that slips can go astray.
            far |= Math.abs(p.x) > edge || Math.abs(p.y) > SIDE;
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
                // The slowest runs may not have moved a heavy robot at all. A push that does not move it can't tip it over either.
                if (!braking && elapsed() > 0.3 && Math.abs(moving) < 5) rough[0] += 5 * dt;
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
            double wheelSpeed = axis == 2 ? 12 * Math.abs(moves.omega) : Math.abs(moving);
            if (!braking && elapsed() > ARRIVED && elapsed() < LAUNCHES) {
                int dead = motors.ask(now, toWheels, volts, (axis == 2 ? DriveModel.untuned().kVx : rough[1]) * wheelSpeed);
                if (dead >= 0) return failBecauseOfMotor(dead);
            }
            quickest = Math.max(quickest, wheelSpeed);
            if (!braking || now - brakeAt < 0.45) return false;
            watch(false);
            if (lifted) again();
            else if (driveWheels != null) orQuicker();
            return true;
        }

        /** With odometry wheels there are runs with half of the power, too. Without them only a robot that creeps gets some. */
        private void orQuicker() {
            if (power > 0) quickestAhead = quickest;
            if (power > 0 || power < -0.5 || Math.max(quickest, quickestAhead) > CREEPS) return;
            steps.add(index + 1, new Run(axis, MORE_POWER - power, false));
            steps.add(index + 2, new Run(axis, power - MORE_POWER, false));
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
        final Recording log = new Recording();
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
            if (otos != null) robot.tryHeadingScale(turnScale);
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
            Twist moves = odometry.velocity();
            if (hasDeadMotor(follower)) return true;
            send(follower.update(now, clock.seconds(), p, moves, volts));
            follower.sent(sentAt, toWheels, volts);
            log.add(now, sentAt, 0, volts, 0, 0, false, moves, toWheels);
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
            } else if (log.mirrored(model) > MIRRORED) {
                if (driveWheels == null && otos == null && !asksForWay) {
                    startOver();
                    return true;
                }
                fail("The names in " + motors() + " are in the wrong order. Think back to when the robot "
                        + (driveWheels == null && otos == null ? "first drove a little" : "drove 3 feet for your tape measure") + ". If it went"
                        + " BACKWARD, swap the left names with the right ones. If it went ahead, swap the front names with the back"
                        + " ones. Then tune again.");
                return true;
            }
            if (worst > 6 && longestPause > 0.1) {
                fail(String.format(Locale.US, "The robot strayed %.1f inches from its test path because the Control Hub"
                        + " stopped for %.1f seconds. Restart the robot and tune again.", worst, longestPause));
            } else if (worst > 6) {
                fail(String.format(Locale.US, "The robot strayed %.1f inches from its test path. Check that %s are tight,"
                        + " charge the battery and tune again.", worst, allWheels()));
            }
            return true;
        }
    }

    // ---- Turning recordings into numbers -----------------------------------------------------------------

    private PodCalibration pods() {
        PodCalibration pods =
                new PodCalibration(forwardLeft, rightLeft, strafeForward, forwardReversed, rightReversed, strafeReversed);
        if (otos != null) {
            pods = new PodCalibration(otos.placeLeft(), 0, otos.placeForward(), false, false, false).pointing(otos.angle(), otos.scale());
        }
        return pods.with(driveWheels == null ? standIn : driveWheels);
    }

    private void failBecauseOfWheels(String sign) {
        fail(sign + " Two drive motors have each other's names, or two mecanum wheels are swapped. Check the four motor names in "
                + Words.robot() + ". Seen from above, the rollers of the four wheels have to form an X.");
    }

    /** What names the four drive motors. */
    private static String motors() {
        return Words.code("motors(...)", "lodestar.MyRobot.motors") + " in " + Words.robot();
    }

    private String allWheels() {
        return driveWheels != null ? "the wheels" : otos != null ? "the wheels and the OTOS" : "the wheels and the odometry wheels";
    }

    private void solve() {
        double[] scale = {1, 1, 12}; // so that slow turning counts like slow driving
        double[] grip = new double[3];
        double[] brake = new double[3];
        double[] clean = new double[3]; // pushed harder than this, wheels slip
        for (int a = 0; a < 3; a++) {
            logs[a].close(a == 2 ? 0.15 : 0.6);
            logs[a].look();
            grip[a] = logs[a].hardest(false);
            brake[a] = Math.max(grip[a], logs[a].hardest(true));
            clean[a] = 0.72 * grip[a];
            // Close to tipping over, the wheels on the light side slip.
            if (held && a != 2) clean[a] = Math.min(clean[a], 0.75 * hardestPush);
        }
        // The delay is the same for all three, so choose the one that explains all of them best.
        double bestDelay = 0.03, bestScore = Double.MAX_VALUE;
        for (double delay = 0; delay <= 0.1001; delay += 0.002) {
            double score = 0;
            for (int a = 0; a < 3; a++) {
                double[] fit = logs[a].fit(delay, clean[a], scale[a]);
                score += fit == null ? 1e6 : fit[3];
            }
            if (score < bestScore) {
                bestScore = score;
                bestDelay = delay;
            }
        }
        double[][] fits = new double[3][];
        for (int a = 0; a < 3; a++) {
            fits[a] = logs[a].fit(bestDelay, clean[a], scale[a]);
            if (fits[a] == null || fits[a][0] < NONSENSE) {
                fail("There was not enough clean motion to measure. Give the robot more room and tune again.");
                return;
            }
        }
        if (driveWheels != null) {
            // Wheels that push against each other have to slip. That takes many more volts than anything else.
            double ahead = Math.max(fits[0][0] / fits[2][0] / FIGHTS_AHEAD, fits[0][1] / fits[1][1] / FIGHTS_AHEAD);
            if (ahead > 1 || fits[1][0] > FIGHTS_ASIDE * fits[2][0]) {
                failBecauseOfWheels("Some wheels push against the others when the robot "
                        + (ahead > 1 ? "drives ahead." : "slides to the side."));
                return;
            }
        }
        fitError = Math.sqrt(Math.max(0, bestScore) / 3);
        if (fitError > WORST_FIT) {
            fail(String.format(Locale.US, "The measurements do not fit together (they are off by %.1f V). Check that %s are"
                    + " tight, charge the battery and tune again.", fitError, allWheels()));
            return;
        }
        for (int a = 0; a < 2 && held; a++) {
            // The robot never went all out, so its best run does not show how much the wheels hold. What got lost of each push does.
            // They may hold much more than the robot can use. Gentle runs can't tell how much more, so do not count on it.
            double enough = Math.max(HOLDS, 1.3 * hardestPush), holds = Math.min(enough, logs[a].slipsFrom(bestDelay, fits[a]));
            grip[a] = Math.max(grip[a], holds);
            brake[a] = Math.max(brake[a], Math.min(enough, BRAKES * holds));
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
        if (encoders != null) understandEncoders();
        result = robot.calibration().withDrive(motorReversed, pods(), model).withCurrentUnknown(motors.unknown)
                .withMotors(robot.motorNamesInCode(), names).withOdometry(robot.odometryKind()).withHardestPush(staysDownUpTo());
        if (otos != null) result = result.withHeadingScale(turnScale);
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
        for (Recording d : logs) d.playTo(observer);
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
            for (Recording d : logs) {
                for (int run = 0; run < d.starts.size(); run++) {
                    int first = d.starts.get(run);
                    double next = d.t[first] + BatteryModel.EVERY * time / times;
                    for (int i = first + 1; i < d.end(run); i++) {
                        if (d.t[i] < next) continue;
                        next = d.t[i] + BatteryModel.EVERY;
                        // When it was read, the wheels still had the powers of the loop before.
                        Twist moves = d.moves(i);
                        double load = WheelSolver.load(model, d.powers(i - 1), d.v[i], moves.vx, moves.vy, moves.omega, -1);
                        battery.read(d.t[i], d.v[i], load);
                    }
                }
            }
            sum += battery.sag();
        }
        return sum / times;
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

    /** What the robot waits for somebody to do or to measure, or null. Press its buttons, and go on calling {@link #step}. */
    public Question question() {
        return finished ? null : question;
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
        if (!Arrays.equals(names, robot.motorNamesInCode())) {
            List<String> each = new ArrayList<>();
            for (int i = 0; i < 4; i++) each.add(WHEELS[i] + " \"" + names[i] + "\"");
            out.add("Your motors are not in the order that " + Words.robot() + " says, but there is nothing for you to do. From now on, Lodestar"
                    + " goes by this: " + Words.list(each, " and ") + ".");
        }
        StringBuilder reversed = new StringBuilder();
        for (int i = 0; i < 4; i++) {
            if (motorReversed[i]) reversed.append(reversed.length() == 0 ? "" : ", ").append(WHEELS[i]);
        }
        out.add("Reversed motors: " + (reversed.length() == 0 ? "none" : reversed));
        if (driveWheels != null) {
            out.add(String.format(Locale.US, "Drive encoders: %.1f ticks for an inch ahead, %.1f for an inch to the side",
                    1 / driveWheels.ahead, 1 / driveWheels.sideways));
        } else {
            if (otos != null) {
                out.add(String.format(Locale.US, "OTOS: %.2f in %s and %.2f in %s its turning point, turned %.1f degrees to the %s",
                        Math.abs(strafeForward), strafeForward >= 0 ? "in front of" : "behind",
                        Math.abs(forwardLeft), forwardLeft >= 0 ? "left of" : "right of",
                        Math.abs(Math.toDegrees(otos.angle())), otos.angle() >= 0 ? "left" : "right"));
                out.add(String.format(Locale.US, "It counts %.1f%% too %s inches and %.1f%% too %s degrees. Lodestar corrects that.",
                        Math.abs(100 / otos.scale() - 100), otos.scale() <= 1 ? "many" : "few",
                        Math.abs(100 / turnScale - 100), turnScale <= 1 ? "many" : "few"));
                if (Math.abs(otos.scale() - 1) > SUSPICIOUS) {
                    out.add("Usually an OTOS is off by less than 5% of the inches. Check that it sits 10 mm above the tiles, that its lens is"
                            + " clean, and that the yellow tape is off. Then tune again.");
                }
            } else if (twoForward) {
                out.add(String.format(Locale.US, "Forward wheels: %.2f in left and %.2f in right of its turning point",
                        forwardLeft, -rightLeft));
            } else {
                out.add(String.format(Locale.US, "Forward wheel: %.2f in %s of its turning point",
                        Math.abs(forwardLeft), forwardLeft >= 0 ? "left" : "right"));
            }
            if (otos == null) {
                out.add(String.format(Locale.US, "Strafe wheel: %.2f in %s its turning point",
                        Math.abs(strafeForward), strafeForward >= 0 ? "in front of" : "behind"));
            }
            // Odometry wheels that are plugged into a hub only fail together with it, and then nothing can stand in for them.
            if (otos != null || robot.odometryKind().equals("Pinpoint")) {
                String its = "If the " + robot.odometryKind() + " fails in a match, ";
                out.add(its + (standIn != null ? "the drive wheels stand in for it."
                        : "the robot stops. For the drive wheels to stand in for it, plug in the encoder cables of all four drive motors, and"
                        + " run Auto Tune again."));
            }
        }
        out.add(String.format(Locale.US, "Top speed at 12 V: %.0f in/s forward, %.0f in/s sideways, %.0f deg/s turning",
                model.topSpeedForward(12), model.topSpeedStrafe(12), Math.toDegrees(model.topSpeedTurn(12))));
        if (driveWheels != null) {
            out.add(String.format(Locale.US, "Lodestar pushes at most %.0f in/s^2, so that the drive wheels hardly slip.",
                    robot.tuning().hardestPush()));
        } else {
            out.add(String.format(Locale.US, "Grip: speeds up at %.0f in/s^2 and brakes at %.0f; sideways %.0f and %.0f",
                    model.maxAccelX, model.maxBrakeX, model.maxAccelY, model.maxBrakeY));
        }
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
        out.add(String.format(Locale.US, "Test path%s: strayed %.2f in at most, stopped %.2f in from the end",
                driveWheels == null ? "" : ", as its own wheels see it", testError, testEnd));
        out.addAll(notes);
        if (driveWheels == null && otos == null && !asksForWay) {
            out.add("When it first drove a little, its front went ahead. If you saw its BACK go first, swap two pairs of names in "
                    + motors() + ": front left with back right, and front right with back left.");
        }
        return out;
    }
}
