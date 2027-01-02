package io.github.rejatkrishnan.lodestar.sim;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.control.BatteryModel;
import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.control.Drivetrain;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.AnalogEncoder;
import io.github.rejatkrishnan.lodestar.hardware.CodeFiles;
import io.github.rejatkrishnan.lodestar.hardware.CrServoIO;
import io.github.rejatkrishnan.lodestar.hardware.EncoderIO;
import io.github.rejatkrishnan.lodestar.hardware.Hub;
import io.github.rejatkrishnan.lodestar.hardware.Level;
import io.github.rejatkrishnan.lodestar.hardware.Logs;
import io.github.rejatkrishnan.lodestar.hardware.MotorIO;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.hardware.SensorIO;
import io.github.rejatkrishnan.lodestar.hardware.ServoIO;
import io.github.rejatkrishnan.lodestar.hardware.Storage;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.DriveWheelOdometry;
import io.github.rejatkrishnan.lodestar.localization.Odometry;
import io.github.rejatkrishnan.lodestar.localization.OtosOdometry;
import io.github.rejatkrishnan.lodestar.localization.PodCalibration;
import io.github.rejatkrishnan.lodestar.localization.TagCamera;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.localization.WheelOdometry;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.Mechanism;
import io.github.rejatkrishnan.lodestar.mechanism.PositionMotor;
import io.github.rejatkrishnan.lodestar.mechanism.Sensor;
import io.github.rejatkrishnan.lodestar.plan.Intake;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.plan.Solid;
import io.github.rejatkrishnan.lodestar.season.Game;
import java.io.File;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Properties;
import java.util.Random;
import java.util.Set;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/** A whole simulated robot. Your {@code Robot} class runs on it unchanged. */
public final class SimHardware implements RobotHardware {
    /** Inches from the middle of the field to a wall. A real field may well be so much smaller than the drawing. */
    private static final double WALL = 70.5;

    public final MecanumSim sim;
    public final SimPods pods;
    public final SimOtos otos;
    public SimField field;

    /** Everything is plugged into the Control Hub, unless you say that it is plugged into this one. */
    public final SimHub expansionHub = new SimHub(this);

    /** Which drive motors are wired backward. The code has to find this out. */
    public boolean[] motorsBackward = {true, false, true, false};

    /** Which wheel each of the four drive motors really turns, for a robot whose motors have each other's names. */
    public int[] motorNames = {0, 1, 2, 3};
    private String[] configured; // the names of these four motors, in the order in which somebody has asked for them first

    /** Set one to false, also while the robot drives, and the power cable of that drive motor is off. */
    public boolean[] motorCables = {true, true, true, true};

    /**
     * What the hub says when a drive motor draws so many amps: {@code currentGain} times as many, and {@code currentOffset} more as long as
     * the motor has power. The chips in real hubs may be off by 20% and by 0.9 A. A gain of 0 stands for one that can't measure its motor.
     */
    public double[] currentGain = {1, 1, 1, 1}, currentOffset = new double[4];

    /** Which encoders of the drive motors count the other way than their motors turn. */
    public boolean[] encodersBackward = new boolean[4];

    /** Whose encoder is plugged in where the one of each drive motor should be, or -1 for none. Then the hub stops counting there. */
    public int[] encoderCables = {0, 1, 2, 3};
    private final double[] counted = new double[4], counters = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
    private final double[] turns = new double[4]; // the powers of the wheels
    private final boolean[] letGo = new boolean[4]; // whether a hub does not drive one of the motors at all

    /** How far off the cameras' measured mounts are, in inches and degrees. */
    public double mountError = 0.4, mountAngleError = 0.6;

    /** Where the cameras really are, if that is something quite different. Without it, one that nobody has measured sits where most of them are. */
    public CameraMount cameraAt;

    /** Keeps the log of each run, unless it is null. */
    public Logs logs;

    /** The storage of the real robot that this one stands in for, or null. Numbers from the dashboard and the team's code are there. */
    public Storage standsInFor;

    /** False if the next program must not know anything of what this robot does and learns. */
    public boolean remembers = true;

    private final Map<String, SimMotor> motors = new HashMap<>();
    private final Map<String, SimServo> servos = new HashMap<>();
    private final Map<String, SimSensor> sensors = new HashMap<>();
    private final Map<String, SimEncoder> encoders = new HashMap<>(); // those without a motor
    private Hub mainHub; // for what is plugged into its analog ports, or null
    private final List<SimCamera> cameras = new ArrayList<>();

    /** Driving into something is worth a word if it is faster than so many in/s. That is known after so many seconds. */
    private static final double HARD = 5, HITS_FOR = 0.1;
    private int hitsTold;

    /** Other robots on the simulated field. */
    public final List<SimRobot> others = new ArrayList<>();

    /** Balls that lie on it, see {@link Solid#ball}. The camera that looks for robots sees them, but the robot drives as if they weren't there. */
    public final List<Solid> balls = new ArrayList<>();

    /** Balls that lie on it, too, but these roll, and the robot can take them in. */
    public final SimBalls loose;
    private SimPinpoint pinpoint; // of the latest OpMode
    private OtosOdometry optical; // what has read the OTOS last
    private String eye; // the name of the Pinpoint or the OTOS
    private Supplier<Pose> wheels; // how far they have rolled since the last OpMode
    private double battery = Double.NaN, batteryReadAt, batteryInterval = BatteryModel.EVERY;
    private double lostUntil = -1;
    private double ahead; // seconds that the world has moved further than it was told to
    private RobotCalibration calibration;
    private Properties values;
    private final Random random, current;
    private final long seed;

    public SimHardware(SimConfig config, long seed) {
        this.sim = new MecanumSim(config);
        this.pods = new SimPods(sim, seed);
        this.otos = new SimOtos(sim, pods, seed + 9, this::cannotSee);
        this.random = new Random(seed + 77);
        this.current = new Random(seed + 78);
        this.loose = new SimBalls(this, seed + 79);
        this.seed = seed;
    }

    /**
     * A robot that drives like the one with this tuning, see {@link SimConfig#like}. Its motors, encoders and odometry are mounted as Auto Tune has
     * found them, and once {@link #matchMechanisms} is called, its lifts and launchers are as fast and as heavy as the tuner says.
     */
    public static SimHardware like(RobotCalibration tuned, long seed) {
        SimConfig config = tuned.model.plain ? SimConfig.like(tuned.model, tuned.hardestPush, 0, false, tuned.knowsGrip())
                : SimConfig.like(tuned.model, tuned.pods.driveWheels, tuned.hardestPush);
        return like(tuned, config, 0, seed);
    }

    /** The same for a robot that may have only two drive motors. With plain wheels, Robot.java also says where its middle is. */
    public static SimHardware like(LodestarRobot robot, RobotCalibration tuned, long seed) {
        if (!robot.hasPlainWheels()) return like(tuned, seed);
        String[] names = robot.motorNamesInCode();
        boolean two = names[0].equals(names[2]) && names[1].equals(names[3]);
        double axle = robot.turnsAround();
        return like(tuned, SimConfig.like(tuned.model, tuned.hardestPush, axle, two, tuned.knowsGrip()), axle, seed);
    }

    /** @param axle so many inches the point that it turns around is in front of its middle, if the tuning doesn't know that */
    private static SimHardware like(RobotCalibration tuned, SimConfig config, double axle, long seed) {
        PodCalibration pods = tuned.pods.movedBy(axle, 0);
        SimHardware it = new SimHardware(config, seed);
        for (int i = 0; i < 4; i++) {
            it.motorsBackward[i] = tuned.motorReversed[i];
            if (tuned.currentUnknown[i]) it.currentGain[i] = 0;
            if (pods.driveWheels != null) it.encodersBackward[i] = it.motorsBackward[i] != pods.driveWheels.reversed[i];
        }
        if (pods.driveWheels != null) it.pods.ticksPerTurn = 1.005 * it.sim.inchesPerTurn() / pods.driveWheels.ahead;
        it.pods.forwardLeft = it.otos.left = pods.forwardLeft;
        it.pods.forwardRightLeft = pods.forwardRightLeft;
        it.pods.strafeForward = it.otos.forward = pods.strafeForward;
        it.pods.forwardReversed = pods.forwardReversed;
        it.pods.forwardRightReversed = pods.forwardRightReversed;
        it.pods.strafeReversed = pods.strafeReversed;
        it.otos.angle = pods.angle;
        it.otos.scaleError = 1 / pods.scale - 1;
        it.pods.gyroScale = it.otos.gyroScale = 1 / tuned.headingScale - 1;
        it.calibration = tuned;
        return it;
    }

    /** Puts the robot somewhere without the robot knowing. */
    public void place(Pose pose) {
        sim.place(pose);
        pods.replaced();
        otos.replaced();
    }

    /**
     * The same robot for several threads. Every call waits until the others are done with theirs. Whoever moves the world meanwhile, or looks
     * at it, has to hold this one: {@code synchronized (hardware) { hardware.advance(0.010); }}.
     */
    public RobotHardware shared() {
        return Shared.of(this);
    }

    /** Moves the world forward. Call this once per loop with how long the loop took. */
    public void advance(double seconds) {
        double left = seconds - ahead;
        while (left > 1e-9) {
            for (int i = 0; i < 4; i++) sim.connected[motorNames[i]] = motorCables[i] && !letGo[i];
            double from = sim.seconds();
            sim.advance(Math.min(0.001, left));
            double dt = sim.seconds() - from; // the world moves in whole steps
            pods.roll(dt);
            if (pinpoint != null) pinpoint.step(dt);
            if (optical != null) otos.step(dt);
            double draws = 0;
            for (SimMotor m : motors.values()) {
                m.advance(dt, sim.voltage());
                draws += m.draws();
            }
            for (SimEncoder e : encoders.values()) e.step();
            for (SimServo s : servos.values()) s.step(dt);
            sim.othersDraw(draws * sim.config.stallCurrent);
            for (int i = 0; i < others.size(); i++) others.get(i).advance(dt, sim);
            loose.advance(dt);
            for (SimCamera c : cameras) c.advance();
            expansionHub.step();
            left -= dt;
        }
        ahead = -left;
    }

    /** Makes every reading of the odometry fail for a while, as with a loose cable. */
    public void loseOdometry(double seconds) {
        lostUntil = sim.seconds() + seconds;
    }

    /** Makes the odometry count from zero again, as after losing power for a moment. */
    public void restartOdometry() {
        pods.restart();
        otos.restart();
        if (pinpoint != null) pinpoint.restart();
        else if (optical == null) Arrays.fill(counted, 0); // then it was the hub
    }

    /** The hub with these devices was without power. */
    void sensorsStartAgain(Set<String> names) {
        if (!names.contains(eye)) return;
        otos.restart();
        if (pinpoint != null) pinpoint.losePower();
    }

    /** Lets the OTOS see nothing for a while, for example because the robot drives over something. */
    public void hideFloor(double seconds) {
        otos.hideFloor(seconds);
    }

    /** Makes the robot tremble for a while without going anywhere, as hands on it do. */
    public void shake(double seconds) {
        pods.shake(seconds);
    }

    /** Makes the robot tremble for a while as a running flywheel does, which is quicker and much less than hands do. */
    public void hum(double seconds) {
        pods.hum(seconds);
    }

    /** Makes the gyro of the Pinpoint or the OTOS count too much, as when somebody touched the robot while it calibrated. */
    public void spoilGyro(double degreesPerSecond) {
        otos.spoilGyro(Math.toRadians(degreesPerSecond));
        if (pinpoint != null) pinpoint.error = Math.toRadians(degreesPerSecond);
    }

    private boolean lost() {
        return sim.seconds() < lostUntil;
    }

    /** True while the Pinpoint or the OTOS can't be read. */
    private boolean cannotSee() {
        return lost() || expansionHub.has(eye) && !expansionHub.reaches();
    }

    /** How far an odometry wheel has rolled, and how fast it does, in inches. A hub that cannot read its encoder says zero. */
    private DoubleSupplier encoder(String name, DoubleSupplier rolled, DoubleSupplier speed) {
        if (!expansionHub.has(name)) return () -> lost() ? 0 : rolled.getAsDouble();
        double ticks = pods.ticksPerInch; // that is how a hub counts
        expansionHub.ofOdometry(name);
        return expansionHub.encoder(name, () -> rolled.getAsDouble() * ticks, () -> speed.getAsDouble() * ticks, ticks);
    }

    /** Gives the simulated motors loads that suit the mechanisms they drive. */
    public void matchMechanisms(LodestarRobot robot) {
        for (Mechanism m : robot.mechanisms()) {
            if (m instanceof Flywheel) ((Flywheel) m).match(all(((Flywheel) m).motorNames()));
            if (hasEncoder(m)) ((PositionMotor) m).match(all(((PositionMotor) m).motorNames()), ofIts((PositionMotor) m));
            SimSensor sensor = simSensor(m.name());
            if (sensor == null || !(m instanceof Sensor)) continue;
            sensor.backward = ((Sensor) m).isReversed();
            sensor.takesTime |= ((Sensor) m).measures();
        }
    }

    /** On a real robot, lifts, arms and turrets are still where the last program has left them. */
    public void leaveMechanismsWhereTheyWere(LodestarRobot robot) {
        for (Mechanism m : robot.mechanisms()) {
            if (hasEncoder(m)) ((PositionMotor) m).leaveWhereItWas(all(((PositionMotor) m).motorNames())[0]);
        }
    }

    /** Gets everything ready around a robot that has just found its hardware: mechanisms that fit it, and a field before the match. */
    public void setUp(LodestarRobot robot, boolean driverControl) {
        for (Mechanism m : robot.mechanisms()) {
            if (m instanceof PositionMotor) ((PositionMotor) m).guessNumbers();
        }
        matchMechanisms(robot);
        if (driverControl) leaveMechanismsWhereTheyWere(robot);
        if (field != null && robot.game() != null) robot.game().begin(field);
    }

    /** Puts the field around a robot of this size: its walls, and what stands on it. */
    public void surround(LodestarRobot robot) {
        sim.walls(WALL, robot.length(), robot.width());
        furnish(robot);
    }

    /** Puts everything on the field that stands on it, as far as it is in the way of this robot. */
    public void furnish(LodestarRobot robot) {
        Game game = robot.game();
        if (game == null) return;
        List<Solid> solids = game.solids();
        for (Solid s : solids) sim.put(s, robot.height() > 0 ? robot.height() : game.tallest());
        if (solids.isEmpty()) for (Obstacle o : robot.obstacles()) sim.put(o);
    }

    /**
     * Puts the balls of its game onto the floor, as they lie there in the middle of a match, and this robot's intake can take them in. Connect the
     * robot first.
     */
    public void scatter(LodestarRobot robot) {
        if (robot.game() == null) return;
        robot.game().scatter(loose, robot);
        Intake its = robot.traffic().intake();
        loose.intake.width = 2 * its.half;
        loose.intake.reaches = its.reaches;
        loose.intake.faces = Math.toDegrees(its.faces);
        for (Mechanism m : robot.mechanisms()) {
            SimSensor sensor = simSensor(m.name());
            if (sensor != null && m instanceof Sensor && ((Sensor) m).ball() >= 0) loose.isSeenBy(sensor, ((Sensor) m).ball());
        }
    }

    /**
     * What the robot has driven into, in words, since somebody has asked this the last time. Only what it hit hard, because a robot may well be
     * meant to touch something slowly. And not the walls, against which many robots line up.
     *
     * @param startedAt when START was, by the clock of the simulated world
     */
    public List<String> newHits(double startedAt) {
        List<String> all = new ArrayList<>();
        List<MecanumSim.Hit> hits = sim.hits();
        for (; hitsTold < hits.size() && sim.seconds() - hits.get(hitsTold).time > HITS_FOR; hitsTold++) {
            MecanumSim.Hit hit = hits.get(hitsTold);
            if (hit.speed() < HARD || hit.time < startedAt) continue;
            all.add(String.format(Locale.US, "After %.1f s, the robot drove into the %s at %.0f in/s. It was at x %.1f, y %.1f then.",
                    hit.time - startedAt, hit.what, hit.speed(), hit.robot.x, hit.robot.y));
        }
        return all;
    }

    /**
     * Puts so many more robots on the field, away from this one. They drive from place to place around these things, and rest at some of them. They
     * brake for this one.
     *
     * @param length how long this one is, in inches, and {@code width} how wide
     */
    public void crowd(int robots, List<Obstacle> field, double length, double width) {
        for (int i = 0; i < robots; i++) others.add(SimRobot.wandering(field, others, truePose(), random.nextLong()).against(length, width));
    }

    /** Puts a robot where its program begins. One that has to find out where it is may stand anywhere, for example in front of its driver. */
    public void placeAtItsStart(LodestarRobot robot) {
        Pose p = robot.pose();
        double side = p.heading < 0 ? -1 : 1;
        place(robot.drive.isLost() ? new Pose(48 * side, -36 * side, p.heading) : p);
    }

    private SimMotor[] all(String[] names) {
        SimMotor[] found = new SimMotor[names.length];
        for (int i = 0; i < names.length; i++) found[i] = motors.get(names[i]);
        return found;
    }

    private static boolean hasEncoder(Mechanism m) {
        return m instanceof PositionMotor && ((PositionMotor) m).hasEncoder();
    }

    private SimEncoder ofIts(PositionMotor motor) {
        return motor.encoderName() == null ? null : simEncoder(motor.encoderName());
    }

    /** What turns a mechanism: a motor, or a continuous servo. */
    public SimMotor simMotor(String name) {
        return motors.get(name);
    }

    /** An encoder that does not belong to a motor. */
    public SimEncoder simEncoder(String name) {
        return encoders.computeIfAbsent(name, n -> new SimEncoder(sim));
    }

    public SimServo simServo(String name) {
        return servos.get(name);
    }

    /** Null if nobody has asked for it, as in a dry run, where the real sensors count. */
    public SimSensor simSensor(String name) {
        return sensors.get(name);
    }

    public List<SimCamera> cameras() {
        return cameras;
    }

    @Override
    public Clock clock() {
        return sim;
    }

    @Override
    public void beginLoop() {
        expansionHub.beginLoop();
        if (mainHub != null) mainHub.beginLoop();
    }

    @Override
    public List<Hub> hubs() {
        return expansionHub.inUse();
    }

    @Override
    public Drivetrain drivetrain(String[] names, boolean[] reversed) {
        sim.twoMotors = names[0].equals(names[2]) && names[1].equals(names[3]);
        DriveMotor[] motors = new DriveMotor[4];
        MotorIO[] elsewhere = new MotorIO[4]; // those at the other hub
        Arrays.fill(turns, 0);
        for (int i = 0; i < 4; i++) {
            int motor = motorCalled(names, i);
            motors[i] = new DriveMotor(motor, reversed[i]);
            if (!expansionHub.has(names[i])) continue;
            elsewhere[i] = expansionHub.motor(names[i], motors[i], () -> count(motor), () -> countsPerSecond(motor));
            elsewhere[i].setBrake(true);
        }
        return new Drivetrain() {
            @Override
            public void setPowers(double fl, double fr, double bl, double br) {
                double[] powers = {fl, fr, bl, br};
                for (int i = 0; i < 4; i++) {
                    if (elsewhere[i] == null) motors[i].set(powers[i]);
                    else elsewhere[i].setPower(powers[i]);
                }
                sim.setPowers(turns[0], turns[1], turns[2], turns[3]);
            }

            @Override
            public double amps(int motor) {
                return elsewhere[motor] == null ? motors[motor].amps() : elsewhere[motor].amps();
            }

            @Override
            public boolean listens(int motor) {
                return elsewhere[motor] == null || elsewhere[motor].answers();
            }

            @Override
            public double lostPowerAt(int motor) {
                return elsewhere[motor] == null ? Double.NEGATIVE_INFINITY : elsewhere[motor].lostAt();
            }

            @Override
            public double voltage() {
                return SimHardware.this.voltage();
            }
        };
    }

    /** A drive motor, whichever hub it is plugged into. */
    private final class DriveMotor implements SimHub.Device {
        private final int motor;
        private final boolean reversed;

        DriveMotor(int motor, boolean reversed) {
            this.motor = motor;
            this.reversed = reversed;
        }

        void set(double power) {
            int wheel = motorNames[motor];
            turns[wheel] = Double.isNaN(power) ? 0 : reversed == motorsBackward[wheel] ? power : -power;
            letGo[motor] = false;
        }

        @Override
        public void give(double power) {
            set(power);
            sim.setPowers(turns[0], turns[1], turns[2], turns[3]);
        }

        @Override
        public void letGo() {
            letGo[motor] = true;
        }

        @Override
        public void setBrake(boolean brake) {
            sim.brakes[motorNames[motor]] = brake;
        }

        /** A hub is off by a few hundredths of an amp. */
        @Override
        public double amps() {
            int wheel = motorNames[motor];
            double says = currentGain[motor] * sim.amps(wheel) + (turns[wheel] == 0 ? 0 : currentOffset[motor]);
            return Math.abs(says + 0.03 * sim.config.sensorNoise * current.nextGaussian());
        }
    }

    @Override
    public Odometry pinpoint(String name, OdometryPod pod, RobotCalibration c) {
        eye = name;
        pinpoint = new SimPinpoint(pods, c.pods, seed + 5, sim.config, pinpoint, this::cannotSee).at(expansionHub.ofOdometry(name), sim);
        return pinpoint;
    }

    @Override
    public Odometry otos(String name, RobotCalibration c) {
        eye = name;
        optical = new OtosOdometry(otos, optical, c.pods, sim);
        Hub hub = expansionHub.ofOdometry(name);
        return hub == null ? optical : optical.at(hub);
    }

    @Override
    public Odometry twoWheels(String forward, String strafe, OdometryPod pod, RobotCalibration c) {
        return goOn(WheelOdometry.twoWheels(encoder(forward, pods::forward, () -> pods.speed(0)),
                encoder(strafe, pods::strafe, () -> pods.speed(2)), pods::gyro, c.pods, sim));
    }

    @Override
    public Odometry driveEncoders(String[] names, RobotCalibration c) {
        return driveEncoders(names, c, this);
    }

    /** @param from what to read, which is this or what stands in for it */
    Odometry driveEncoders(String[] names, RobotCalibration c, RobotHardware from) {
        for (String name : names) expansionHub.ofOdometry(name);
        DriveWheelOdometry next = new DriveWheelOdometry(from.driveTicks(names), from.gyro(), c.pods, from.clock()).after(movedMeanwhile());
        wheels = next::movedSince;
        return next;
    }

    /** Which of the four drive motors has a name. */
    private int motorCalled(String[] names, int i) {
        if (configured == null) configured = names.clone();
        int its = Arrays.asList(configured).indexOf(names[i]);
        return its < 0 ? i : its;
    }

    /** They go on when the cable of a Pinpoint or an OTOS is loose. */
    @Override
    public DoubleSupplier[] driveTicks(String[] names) {
        DoubleSupplier[] encoders = new DoubleSupplier[4];
        for (int i = 0; i < 4; i++) {
            int motor = motorCalled(names, i);
            encoders[i] = expansionHub.has(names[i]) ? expansionHub.encoder(names[i], () -> count(motor), () -> countsPerSecond(motor), 1)
                    : () -> lost() && pinpoint == null && optical == null ? 0 : count(motor);
        }
        return encoders;
    }

    @Override
    public Odometry threeWheels(String left, String right, String strafe, OdometryPod pod, RobotCalibration c) {
        return goOn(WheelOdometry.threeWheels(encoder(left, pods::forward, () -> pods.speed(0)),
                encoder(right, pods::forwardRight, () -> pods.speed(1)), encoder(strafe, pods::strafe, () -> pods.speed(2)),
                pods::gyro, c.pods, sim));
    }

    /** What the hub has counted at the encoder port of a drive motor. */
    private double count(int motor) {
        int cable = encoderCables[motor];
        double now = Double.NaN;
        if (cable >= 0) {
            int wheel = motorNames[cable];
            now = motorsBackward[wheel] == encodersBackward[wheel] ? pods.driveWheel(wheel) : -pods.driveWheel(wheel);
        }
        if (now != counters[motor] && !Double.isNaN(now - counters[motor])) counted[motor] += now - counters[motor];
        counters[motor] = now;
        return counted[motor];
    }

    /** How fast it counts there. */
    private double countsPerSecond(int motor) {
        int cable = encoderCables[motor];
        if (cable < 0) return 0;
        int wheel = motorNames[cable];
        double turns = sim.turnsPerSecond(wheel) * pods.ticksPerTurn;
        return motorsBackward[wheel] == encodersBackward[wheel] ? turns : -turns;
    }

    private Odometry goOn(WheelOdometry next) {
        next.after(movedMeanwhile());
        wheels = next::movedSince;
        return next;
    }

    private Pose movedMeanwhile() {
        return wheels == null ? null : wheels.get();
    }

    @Override
    public DoubleSupplier gyro() {
        return pods::gyro;
    }

    @Override
    public TagCamera webcam(String name, CameraMount mount, TagMap map) {
        // The SDK reports tags that belong to a cluster only as the cluster.
        return camera(name, mount, map, !map.clusters().isEmpty());
    }

    private SimCamera camera(String name, CameraMount said, TagMap map, boolean clusters) {
        if (field == null) field = new SimField(map);
        // Here nobody can find out where a real camera sits. So programs are to use the simulated one right away.
        CameraMount mount = said.measured || cameraAt != null ? said : said.measuredAs(said);
        CameraMount real = cameraAt != null ? cameraAt : new CameraMount(
                mount.forward + mountError * random.nextGaussian(), mount.left + mountError * random.nextGaussian(),
                mount.up + mountError * random.nextGaussian(), mount.yaw + mountAngleError * random.nextGaussian(),
                mount.pitch + mountAngleError * random.nextGaussian(),
                mount.roll + mountAngleError * random.nextGaussian());
        SimCamera c = new SimCamera(sim, field, name, mount, real, seed + 5 + cameras.size());
        c.seesClusters = clusters;
        Random lens = new Random(31 * seed + 1000 + cameras.size());
        c.nearer = 0.012 * lens.nextGaussian();
        c.bend = 0.04 * lens.nextGaussian();
        c.late = 0.02 + 0.008 * lens.nextGaussian();
        c.others = others;
        c.balls = balls;
        c.loose = loose;
        cameras.add(c);
        return c;
    }

    @Override
    public TagCamera limelight(String name, CameraMount mount, TagMap map) {
        SimCamera c = camera(name, mount, map, false);
        c.focalPixels = 1220;
        c.delay = 0.035;
        c.late *= 0.3; // it knows how long it took
        return c;
    }

    @Override
    public RobotCalibration loadCalibration() {
        return calibration;
    }

    @Override
    public void saveCalibration(RobotCalibration newCalibration) {
        calibration = newCalibration;
    }

    @Override
    public Properties loadValues() {
        return standsInFor == null ? values : standsInFor.loadValues();
    }

    @Override
    public void saveValues(Properties newValues) {
        if (standsInFor == null) values = newValues;
        else standsInFor.saveValues(newValues);
    }

    @Override
    public boolean hasPages() {
        return standsInFor == null || standsInFor.hasPages();
    }

    @Override
    public CodeFiles code() {
        return standsInFor == null ? null : standsInFor.code();
    }

    @Override
    public File uploads() {
        return standsInFor == null ? null : standsInFor.uploads();
    }

    @Override
    public boolean remembers() {
        return remembers;
    }

    @Override
    public Level level() {
        return new Level() {
            private double error;

            @Override
            public void reset() {
                error = 0;
            }

            @Override
            public double lean() {
                error += 0.02 * sim.config.sensorNoise * random.nextGaussian();
                return Math.abs(sim.felt() + error);
            }
        };
    }

    @Override
    public Logs logs() {
        return logs;
    }

    @Override
    public boolean isSimulated() {
        return true;
    }

    @Override
    public Pose truePose() {
        return sim.truePose();
    }

    @Override
    public int countsToTheLeft() {
        return pods.strafeReversed ? -1 : 1;
    }

    @Override
    public List<Pose> trueOthers() {
        List<Pose> all = new ArrayList<>();
        for (SimRobot o : others) all.add(new Pose(o.x, o.y, o.heading));
        return all;
    }

    @Override
    public List<Solid> trueBalls() {
        List<Solid> all = new ArrayList<>(balls);
        loose.addTo(all);
        return all;
    }

    @Override
    public MotorIO motor(String name) {
        SimMotor motor = motors.computeIfAbsent(name, n -> new SimMotor(sim.seconds()));
        return expansionHub.has(name) ? expansionHub.motor(name, motor, motor::rawTicks, motor::rawTicksPerSecond) : motor;
    }

    @Override
    public ServoIO servo(String name) {
        SimServo servo = servos.computeIfAbsent(name, n -> new SimServo());
        return expansionHub.has(name) ? expansionHub.servo(name, servo) : servo;
    }

    @Override
    public CrServoIO crServo(String name) {
        SimServo servo = servos.computeIfAbsent(name, n -> new SimServo());
        servo.turns(motors.computeIfAbsent(name, n -> new SimMotor(sim.seconds(), true)));
        return expansionHub.has(name) ? expansionHub.servo(name, servo) : servo;
    }

    @Override
    public EncoderIO encoder(String name) {
        SimEncoder its = simEncoder(name);
        boolean second = expansionHub.has(name);
        if (its.isAnalog) return new AnalogEncoder(second ? expansionHub.hub() : mainHub(), its::volts, SimEncoder.VOLTS);
        return second ? expansionHub.encoder(name, its::ticks, its::ticksPerSecond) : its;
    }

    /** The hub that runs the program. It always answers. */
    private Hub mainHub() {
        if (mainHub != null) return mainHub;
        mainHub = new Hub(new Hub.Link() {
            @Override
            public String name() {
                return "The Control Hub";
            }

            @Override
            public boolean read() {
                return true;
            }

            @Override
            public double count(int port) {
                return 0;
            }

            @Override
            public double speed(int port) {
                return 0;
            }

            @Override
            public boolean answers() {
                return true;
            }

            @Override
            public void forget() {}
        }, false, sim);
        return mainHub;
    }

    @Override
    public SensorIO sensor(String name) {
        return sensors.computeIfAbsent(name, n -> new SimSensor());
    }

    /** Reading the battery takes time on a hub, so just like there it is read only now and then. */
    @Override
    public double voltage() {
        double now = sim.seconds();
        if (Double.isNaN(battery) || now - batteryReadAt >= batteryInterval) {
            battery = sim.voltage();
            batteryReadAt = now;
        }
        return battery;
    }

    @Override
    public void readVoltageOften(boolean often) {
        batteryInterval = often ? 0 : BatteryModel.EVERY;
    }
}
