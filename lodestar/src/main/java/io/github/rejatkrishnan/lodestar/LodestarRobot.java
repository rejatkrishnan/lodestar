package io.github.rejatkrishnan.lodestar;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Scheduler;
import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.control.DriveModel;
import io.github.rejatkrishnan.lodestar.control.Tuning;
import io.github.rejatkrishnan.lodestar.dashboard.Dashboard;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.CrServoIO;
import io.github.rejatkrishnan.lodestar.hardware.Devices;
import io.github.rejatkrishnan.lodestar.hardware.Hub;
import io.github.rejatkrishnan.lodestar.hardware.MotorIO;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.hardware.ServoIO;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.DriveWheelOdometry;
import io.github.rejatkrishnan.lodestar.localization.HeadingCorrection;
import io.github.rejatkrishnan.lodestar.localization.Odometry;
import io.github.rejatkrishnan.lodestar.localization.OwnWheels;
import io.github.rejatkrishnan.lodestar.localization.ReadyCheck;
import io.github.rejatkrishnan.lodestar.localization.SafeOdometry;
import io.github.rejatkrishnan.lodestar.localization.SpareGyro;
import io.github.rejatkrishnan.lodestar.localization.StandIn;
import io.github.rejatkrishnan.lodestar.localization.SteadyGyro;
import io.github.rejatkrishnan.lodestar.localization.TagCamera;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.mechanism.Mechanism;
import io.github.rejatkrishnan.lodestar.season.Game;
import java.util.ArrayList;
import java.util.Collection;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Objects;

/**
 * Describes one robot. Make a class called {@code Robot} that extends this one, and say what the robot
 * has in its constructor. That is the only setup Lodestar needs.
 *
 * <pre>{@code
 * public class Robot extends LodestarRobot {
 *     public final Roller intake = add(new Roller("intake"));
 *     public final Positions claw = add(new Positions("claw").at("open", 0.2).at("closed", 0.55));
 *
 *     public Robot() {
 *         motors("frontLeft", "frontRight", "backLeft", "backRight");
 *         pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
 *         webcam("Webcam 1", CameraMount.at(7, 0, 9).pitchUp(35));
 *         game(new Biobuzz());
 *     }
 * }
 * }</pre>
 *
 * <p>Names in quotes are the ones in the robot configuration on the Driver Station. Motor directions,
 * odometry wheel positions and motor constants are not here because Auto Tune measures them.
 *
 * <p>A robot without a Pinpoint says {@link #otos}, {@link #twoWheels}, {@link #threeWheels} or {@link #driveEncoders} instead.
 */
public abstract class LodestarRobot {
    /** Drives the robot. It is ready once INIT has been pressed. */
    public Drive drive;

    private interface CameraMaker {
        TagCamera make(RobotHardware hardware, RobotCalibration calibration, TagMap map);
    }

    /** Makes the odometry from the hardware. Lets a team plug in a sensor Lodestar does not know. */
    public interface OdometryMaker {
        Odometry make(RobotHardware hardware, RobotCalibration calibration);
    }

    private static final String DRIVE_ENCODERS = "drive encoders";

    /** The drivers hear about a drive motor once it has done nothing for so many seconds, but not about a plug that slips for a moment. */
    private static final double DEAD_FOR = 2;

    private String[] motorNames;
    private OdometryMaker odometryMaker;
    private String odometryKind = "none";
    private int odometryWheels = -1; // how many, or 0 for a sensor that looks at the floor, or -1 if only the team knows how it works
    private boolean checksCables = true;
    private final List<CameraMaker> cameraMakers = new ArrayList<>();
    private final Map<String, CameraMount> camerasInCode = new HashMap<>();
    private final List<Mechanism> mechanisms = new ArrayList<>();
    private final Tuning tuning = new Tuning();
    private TagMap map = new TagMap();
    private Game game;
    private double length = 18, width = 18;
    private boolean measured; // somebody has said how large the robot is
    private boolean dashboardOn = true;
    private RobotCalibration written;
    private double[] wheelsAt; // forward wheel left, strafe wheel in front, right-hand forward wheel left
    private String wheelsLine; // the line in Robot.java that says so
    private RobotCalibration placed; // the calibration as seen from the robot's position
    private SteadyGyro gyro;
    private ReadyCheck readyCheck;
    private HeadingCorrection heading;
    private StandIn standIn;
    private String notReady;
    private RunLog log;
    private final List<Object> liveOwners = new ArrayList<>();
    private final List<String> warnings = new ArrayList<>();
    private final Map<String, String> said = new HashMap<>(); // each problem, and how the drivers were told
    private String saidOfCables; // the last thing that they heard about cables that are mixed up
    private List<Hub> hubs = Collections.emptyList();
    private final Map<Hub, String> saidOfHubs = new HashMap<>(); // the last thing that they heard about each of them
    private final Map<Mechanism, String> saidOfMechanisms = new HashMap<>();
    private Odometry itself; // the odometry, without anything that stands in for it
    boolean practices; // it only warms up for the real robot, which must not hear about it, see WarmUp
    private double odometryWorkedAt;
    private boolean started, waiting, ready, beingPlaced;

    private RobotHardware hardware;
    private RobotCalibration calibration;
    private Scheduler scheduler;
    private Clock clock;
    private double lastLoop, loopSeconds = 0.01, slowest, allWorkedAt; // the last one: when no drive motor was dead
    private int loops;

    // ---- Describing the robot ------------------------------------------------------------------------

    /** The four drive motors. */
    protected final void motors(String frontLeft, String frontRight, String backLeft, String backRight) {
        motorNames = new String[] {frontLeft, frontRight, backLeft, backRight};
    }

    /** Odometry from a goBILDA Pinpoint with two odometry wheels plugged into it. */
    protected final void pinpoint(String name, OdometryPod pod) {
        odometry("Pinpoint", (h, c) -> h.pinpoint(name, pod, c));
        odometryWheels = 2;
    }

    /**
     * Odometry from a SparkFun OTOS, which looks at the floor and needs no wheels. It may sit anywhere on the robot and point any way,
     * because Auto Tune finds that out. But it has to sit flat, 10 mm above the tiles.
     */
    protected final void otos(String name) {
        odometry("OTOS", (h, c) -> h.otos(name, c));
        odometryWheels = 0;
    }

    /**
     * Two odometry wheels plugged into motor encoder ports, plus the Control Hub's gyro.
     *
     * @param forward the motor port the front-to-back wheel is plugged into
     * @param strafe the motor port the side-to-side wheel is plugged into
     */
    protected final void twoWheels(String forward, String strafe, OdometryPod pod) {
        odometry("two wheels", (h, c) -> h.twoWheels(forward, strafe, pod, c));
        odometryWheels = 2;
    }

    /**
     * Three odometry wheels plugged into motor encoder ports: two front-to-back and one side-to-side. The Control Hub's
     * gyro keeps the heading right, and helps out if one of the first two fails.
     */
    protected final void threeWheels(String left, String right, String strafe, OdometryPod pod) {
        odometry("three wheels", (h, c) -> h.threeWheels(left, right, strafe, pod, c));
        odometryWheels = 3;
    }

    /**
     * No odometry wheels. The robot counts how far its drive wheels turn instead, and the Control Hub's gyro gives the heading. The
     * encoder cables of all four drive motors have to be plugged in.
     *
     * <p>Drive wheels slip, so this is less exact than odometry wheels, and a camera helps a lot. The harder they push, the more they
     * slip. So this also makes the robot gentler to its wheels, and sets {@code tuning().maxAcceleration} to 110. Write another number
     * after this line to change that.
     */
    protected final void driveEncoders() {
        odometry(DRIVE_ENCODERS, (h, c) -> h.driveEncoders(motorNames, c));
        tuning.goesByDriveWheels();
    }

    /**
     * Where the odometry wheels are, measured from the middle of the robot. You can leave this out.
     *
     * <p>Auto Tune finds the wheels by turning the robot, so without this line the robot's position is the point it turns around. That
     * is about halfway between its front and back wheels, a little closer to the heavier end. If your drive wheels sit further back or
     * further forward than the middle of the frame, or one end is much heavier, add this line, and the middle is what counts.
     *
     * @param forwardWheelLeft inches the front-to-back wheel is LEFT of the middle; negative if it is right of it
     * @param strafeWheelInFront inches the side-to-side wheel is IN FRONT of the middle; negative if it is behind
     */
    protected final void odometryWheelsAt(double forwardWheelLeft, double strafeWheelInFront) {
        wheelsAt = new double[] {forwardWheelLeft, strafeWheelInFront};
        wheelsLine = "odometryWheelsAt(...)";
    }

    /** The same with three wheels. The right one is right of the middle, so its number is usually negative. */
    protected final void odometryWheelsAt(double leftWheelLeft, double rightWheelLeft, double strafeWheelInFront) {
        wheelsAt = new double[] {leftWheelLeft, strafeWheelInFront, rightWheelLeft};
        wheelsLine = "odometryWheelsAt(...)";
    }

    /**
     * Where the OTOS is, measured from the middle of the robot. You can leave this out, too. It is for the same robots as
     * {@link #odometryWheelsAt}.
     *
     * @param forward inches the OTOS is IN FRONT of the middle; negative if it is behind
     * @param left inches it is LEFT of the middle; negative if it is right of it
     */
    protected final void otosAt(double forward, double left) {
        wheelsAt = new double[] {left, forward};
        wheelsLine = "otosAt(...)";
    }

    /** Any other position sensor. */
    protected final void odometry(String description, OdometryMaker maker) {
        odometryKind = description;
        odometryMaker = maker;
        odometryWheels = -1;
    }

    /** A USB webcam that looks for AprilTags. Call it again for a second camera. */
    protected final void webcam(String name, CameraMount mount) {
        camerasInCode.put(name, mount);
        cameraMakers.add((h, c, m) -> h.webcam(name, calibrated(c, name, mount), m));
    }

    /** A Limelight 3A that looks for AprilTags. Set pipeline 0 to AprilTags with full 3D switched on. */
    protected final void limelight(String name, CameraMount mount) {
        camerasInCode.put(name, mount);
        cameraMakers.add((h, c, m) -> h.limelight(name, calibrated(c, name, mount), m));
    }

    /** Any other camera. */
    protected final void camera(TagCamera camera) {
        cameraMakers.add((h, c, m) -> camera);
    }

    private static CameraMount calibrated(RobotCalibration c, String name, CameraMount mount) {
        CameraMount saved = c.cameras.get(name), then = c.camerasInCode.get(name);
        // If Robot.java has changed since the camera was calibrated, somebody has moved the camera.
        return saved == null || (then != null && !then.isLike(mount)) ? mount : mount.measuredAs(saved);
    }

    /** This season's game, such as {@code new Biobuzz()}. It says where the AprilTags are. */
    protected final void game(Game thisSeason) {
        game = thisSeason;
        map = thisSeason.tags();
    }

    /** Your own AprilTags, for practice without a real field. Use it after {@code game(...)}. */
    protected final void tags(TagMap tagMap) {
        map = tagMap;
    }

    /**
     * The robot's length (front to back) and width in inches. The default is 18 by 18. {@link Drive#squareUp} goes by it, so measure to
     * the outside of what touches a wall.
     */
    protected final void size(double lengthInches, double widthInches) {
        length = lengthInches;
        width = widthInches;
        measured = true;
    }

    /** Adds a mechanism. Use it where you declare the mechanism as a field. */
    protected final <M extends Mechanism> M add(M mechanism) {
        for (Mechanism m : mechanisms) {
            if (m.name().equals(mechanism.name())) {
                throw new IllegalArgumentException("Two mechanisms are called \"" + mechanism.name() + "\"");
            }
        }
        mechanisms.add(mechanism);
        return mechanism;
    }

    /** Settings such as responsiveness. The defaults suit most robots. */
    public final Tuning tuning() {
        return tuning;
    }

    /**
     * Calibration to use when none has been saved on the robot, such as after replacing the Control Hub.
     * Auto Tune and the dashboard show the text to paste here.
     */
    protected final void calibration(String text) {
        written = RobotCalibration.parse(text);
    }

    /** What was given to {@link #calibration(String)}, or null. */
    public final RobotCalibration calibrationInCode() {
        return written;
    }

    /** Switches the laptop dashboard off, for example at a competition. */
    protected final void noDashboard() {
        dashboardOn = false;
    }

    /**
     * Never stops the robot to find out whether its cables are mixed up. This is only for a robot that does that again and again although
     * they are not.
     */
    protected final void noCableCheck() {
        checksCables = false;
    }

    /** Runs without the dashboard, whatever the robot's own class says. For tests and the simulator. */
    public final void hideDashboard() {
        dashboardOn = false;
    }

    // ---- Running -------------------------------------------------------------------------------------

    /** Finds every device and gets ready. {@code LodestarAuto} and {@code LodestarTeleOp} call this. */
    public final void connect(RobotHardware from) {
        if (motorNames == null) {
            throw new IllegalStateException("Call motors(...) in the constructor of your Robot class.");
        }
        if (odometryMaker == null) {
            throw new IllegalStateException(
                    "Call pinpoint(...), otos(...), twoWheels(...), threeWheels(...) or driveEncoders() in the constructor of your"
                            + " Robot class.");
        }
        hardware = from;
        warnings.clear();
        clock = from.clock();
        calibration = from.loadCalibration();
        if (calibration == null) calibration = written != null ? written : RobotCalibration.untuned();
        tuning.staysDownUpTo(calibration.hardestPush);
        scheduler = new Scheduler(clock);
        Devices devices = forMechanisms(from);
        for (Mechanism m : mechanisms) m.doConnect(devices, calibration.mechanisms.get(m.name()));
        placed = aroundTheMiddle(from);
        List<TagCamera> cameras = new ArrayList<>();
        for (CameraMaker c : cameraMakers) cameras.add(c.make(from, placed, map));
        itself = odometryMaker.make(from, placed);
        Odometry sensor = OwnWheels.of(itself, from.gyro(), placed.pods, clock);
        gyro = new SteadyGyro(new SafeOdometry(sensor, clock), placed.pods, clock);
        readyCheck = new ReadyCheck(gyro);
        heading = new HeadingCorrection(gyro, placed.headingScale);
        DriveModel model = placed.model;
        SpareGyro spare = new SpareGyro(from.gyro());
        standIn = new StandIn(heading, from.driveTicks(motorNames), spare, placed.pods, model.pivotForward, model.pivotLeft, clock);
        boolean byWheels = itself instanceof DriveWheelOdometry && placed.pods.driveWheels != null;
        DriveWheelOdometry encoders = byWheels ? (DriveWheelOdometry) itself : null;
        int knownWheels = !checksCables ? -1 : byWheels ? 0 : odometryWheels;
        drive = new Drive(from.drivetrain(motorNames, placed.motorReversed),
                standIn, knownWheels, encoders, spare, cameras, map, placed, tuning, clock, !practices);
        standIn.compareWith(drive.follower().freeRobot());
        hubs = from.hubs();
        if (measured) {
            drive.length = length;
            drive.width = width;
        }
        if (game != null) drive.obstacles = game.obstacles();
        notReady = whyNotReady();
        drive.trusted = notReady == null;
        if (notReady == null && calibration.outdated && !from.isSimulated()) {
            warn("Auto Tune measures more exactly than it did when it tuned this robot. Run it again.");
        }
        lastLoop = clock.seconds();
        loops = 0;
        slowest = 0;
        started = waiting = ready = beingPlaced = false;
        said.clear();
        saidOfCables = null;
        saidOfHubs.clear();
        saidOfMechanisms.clear();
        log = from.logs() == null ? null : new RunLog(Dashboard.opMode(), this);
        scheduler.watch(log);
        for (String problem : problems()) if (log != null) log.note("warning", problem);
        if (liveOwners.isEmpty()) liveOwners.add(this);
        if (dashboardOn) Dashboard.attach(this);
    }

    /** The same devices, with the battery's voltage at every moment. The wheels change it long before it is read again. */
    private Devices forMechanisms(RobotHardware from) {
        return new Devices() {
            @Override
            public MotorIO motor(String name) {
                return from.motor(name);
            }

            @Override
            public ServoIO servo(String name) {
                return from.servo(name);
            }

            @Override
            public CrServoIO crServo(String name) {
                return from.crServo(name);
            }

            @Override
            public double voltage() {
                return drive == null ? from.voltage() : drive.voltageNow();
            }

            @Override
            public void readVoltageOften(boolean often) {
                from.readVoltageOften(often);
            }

            @Override
            public boolean remembers() {
                return !practices;
            }

            @Override
            public List<Hub> hubs() {
                return hubs;
            }

            @Override
            public Clock clock() {
                return from.clock();
            }
        };
    }

    private String whyNotReady() {
        if (hardware.isSimulated()) return null;
        if (!calibration.tuned) return "This robot has not been tuned. Run \"Lodestar 1: Auto Tune\" first.";
        String before = calibration.odometry;
        if (before != null && !before.equals(odometryKind)) {
            return "The robot was tuned with " + before + " odometry, and Robot.java now says " + odometryKind
                    + ". Run \"Lodestar 1: Auto Tune\" again.";
        }
        // Older files do not say what the odometry was, but two of three wheels are never in one place.
        if (before == null && odometryKind.equals("three wheels")
                && Math.abs(calibration.pods.forwardLeft - calibration.pods.forwardRightLeft) < 3) {
            return "The robot was not tuned with three odometry wheels. Run \"Lodestar 1: Auto Tune\" again.";
        }
        return null;
    }

    /**
     * Why the robot must not drive by itself, in words, or null when all is well. It then only follows the
     * driver's sticks, and paths end without moving it.
     */
    public final String notReady() {
        return notReady;
    }

    /** The calibration, with the position of the robot at its middle if Robot.java says where that is. */
    private RobotCalibration aroundTheMiddle(RobotHardware from) {
        if (wheelsAt == null || !calibration.tuned || from.isSimulated()) return calibration;
        double forward = wheelsAt[1] - calibration.pods.strafeForward;
        double left = wheelsAt[0] - calibration.pods.forwardLeft;
        if (wheelsAt.length > 2) left = (left + wheelsAt[2] - calibration.pods.forwardRightLeft) / 2;
        if (Math.abs(forward) > 4 || Math.abs(left) > 2.5) {
            warn(String.format(Locale.US, "%s in Robot.java is not used, because Auto Tune found %s %.1f inches to the side and %.1f"
                    + " inches to the front or back of there. Right of and behind the middle are negative numbers.", wheelsLine,
                    odometryKind.equals("OTOS") ? "it" : "the wheels", Math.abs(left), Math.abs(forward)));
            return calibration;
        }
        return calibration.turningAround(forward, left);
    }

    /**
     * Goes on from where the last program ended, if it ended no longer ago than this. The robot then knows where it stands, and its lifts,
     * arms and turrets know where they are. {@code LodestarTeleOp} calls this.
     */
    public final void resume(double seconds) {
        drive.resume(seconds);
        for (Mechanism m : mechanisms) m.doResume(seconds);
    }

    /** Reads the sensors, runs the commands and moves the robot. Called over and over. */
    public final void loop() {
        if (log != null) log.loopBegins(clock.seconds());
        hardware.beginLoop();
        drive.sense();
        tuning.spareWheels(standIn.sparesWheels());
        // The SDK interrupts this thread when the program has to stop. After that it hands over zeros instead of
        // readings, so nothing may act on them.
        if (Thread.currentThread().isInterrupted()) return;
        sayWhatIsWrong();
        double now = clock.seconds();
        double dt = now - lastLoop;
        lastLoop = now;
        if (loops++ > 5) {
            loopSeconds += 0.05 * (dt - loopSeconds);
            slowest = Math.max(slowest * 0.995, dt);
        }
        partEnds();
        if (dashboardOn) Dashboard.beforeCommands(this);
        scheduler.update();
        partEnds();
        double load = 0;
        for (int i = 0; i < mechanisms.size(); i++) {
            mechanisms.get(i).doUpdate(dt);
            load += mechanisms.get(i).load();
        }
        partEnds();
        drive.act(load);
        partEnds();
        // While the odometry calibrates its gyro, the robot stands still. That is no failure.
        int read = itself.isCalibrating() ? 1 : standIn.readFailed() ? 0 : standIn.isNeeded() ? 2 : 1;
        if (log != null) log.add(now, read, gyro.errorDegrees(), waiting);
        if (dashboardOn) Dashboard.afterLoop(this);
    }

    /** Tells the drivers once about each thing that has failed. */
    private void sayWhatIsWrong() {
        for (int i = 0; i < hubs.size(); i++) sayWhatIsWrongWith(hubs.get(i));
        String problem = standIn.problem(), now = odometryProblem();
        if (!itself.readFailed()) odometryWorkedAt = clock.seconds();
        if (problem == null) problem = now;
        if (hubThatStopsOdometry() != null) {
            // Then it is not the odometry's fault, and the drivers have heard about the hub.
        } else if (problem != null) {
            sayOnce(problem, now == null ? problem : now);
        } else if (waiting && !said.isEmpty()) {
            // Somebody has plugged it in before the match, so nothing is wrong any more.
            takeBack(said.values());
            said.clear();
        }
        problem = drive.cables.problem(motorNames);
        if (!Objects.equals(problem, saidOfCables)) {
            if (saidOfCables != null) takeBack(Collections.singletonList(saidOfCables));
            if (problem != null) warn(problem);
            saidOfCables = problem;
        }
        int dead = drive.follower().deadMotor();
        if (dead < 0) allWorkedAt = clock.seconds();
        if (clock.seconds() - allWorkedAt > DEAD_FOR) {
            String name = motorNames[drive.cables.port(dead)];
            problem = "The " + DriveWheelOdometry.NAMES[dead] + " drive motor (\"" + name + "\") does nothing. Check its cable,"
                    + " and that its wheel sits tight. Until it works again, the robot drives with the other three.";
            sayOnce(problem, problem);
        }
        if (drive.headingLost) {
            problem = "Lodestar no longer knows which way the robot faces. \"Forward\" on the stick is now the robot's own front.";
            sayOnce(problem, problem);
        }
        for (int i = 0; started && i < mechanisms.size(); i++) sayWhatIsWrongWith(mechanisms.get(i));
    }

    /** The drivers see what is wrong with a mechanism for as long as it is. The log has each text once. */
    private void sayWhatIsWrongWith(Mechanism mechanism) {
        String problem = mechanism.problem(), before = saidOfMechanisms.put(mechanism, problem);
        if (Objects.equals(problem, before)) return;
        if (before != null) takeBack(Collections.singletonList(before));
        if (problem == null) return;
        if (said.put(problem, problem) == null) warn(problem);
        else show(problem);
    }

    /** What there is to say about a hub changes when it answers again. */
    private void sayWhatIsWrongWith(Hub hub) {
        if (waiting) hub.isFineNow(); // somebody has plugged it in again before the match
        String problem = hub.problem(), before = saidOfHubs.put(hub, problem);
        if (Objects.equals(problem, before)) return;
        if (before != null) takeBack(Collections.singletonList(before));
        String lane = "hub " + hub.name();
        if (problem != null) warn(lane, problem);
        else if (log != null) log.note("answers", lane, "again");
    }

    /** The hub that keeps the odometry from working, or null. */
    private Hub hubThatStopsOdometry() {
        for (int i = 0; i < hubs.size(); i++) if (hubs.get(i).stopsOdometry(odometryWorkedAt)) return hubs.get(i);
        return null;
    }

    private void sayOnce(String problem, String message) {
        if (said.containsKey(problem)) return;
        said.put(problem, message);
        warn(message);
    }

    /** These are no longer true, so nobody has to see them any more. */
    private void takeBack(Collection<String> messages) {
        warnings.removeAll(messages);
        hardware.clearWarnings();
        for (int i = 0; i < warnings.size(); i++) hardware.warn(warnings.get(i));
    }

    private void warn(String message) {
        warn("", message);
    }

    private void warn(String lane, String message) {
        show(message);
        if (log != null) log.note("warning", lane, message);
    }

    private void show(String message) {
        warnings.add(message);
        hardware.warn(message);
    }

    /** What is wrong with the odometry right now, in words, or null while it works. */
    public final String odometryProblem() {
        String problem = standIn.problem();
        Hub hub = hubThatStopsOdometry();
        if (hub != null) return drive.isBlind() || standIn.isNeeded() ? hub.problem() : null;
        if (drive.isBlind()) return problem == null ? "The odometry stopped sending readings. Check its cables." : problem;
        return problem == null || !standIn.isNeeded() ? null
                : problem + " Until it works again, the robot goes by its drive wheels, which is less exact.";
    }

    /** Ends a program that is of no use without the odometry. The Driver Station then shows what is wrong with it. */
    public final void needsOdometry() {
        if (!gyro.readFailed()) return;
        String problem = gyro.problem();
        throw new IllegalStateException(problem != null ? problem : "The odometry does not answer. Check its cables.");
    }

    /** Everything that is wrong right now, in words. */
    public final List<String> problems() {
        List<String> all = new ArrayList<>(warnings);
        if (notReady != null) all.add(notReady);
        String camera = cameraProblem();
        if (camera != null) all.add(camera);
        for (Mechanism m : mechanisms) if (m.problem() != null && !all.contains(m.problem())) all.add(m.problem());
        return all;
    }

    /** What is wrong with a camera, or null. While people still carry the robot around, what it sees proves nothing. */
    public final String cameraProblem() {
        String first = drive.cameraToCalibrate();
        return first != null || beingPlaced ? first : drive.cameraProblem();
    }

    private void partEnds() {
        if (log != null) log.partEnds(clock.seconds());
    }

    /**
     * One loop between INIT and START. It also gets the gyro ready once nobody touches the robot.
     *
     * @param mayMove true when people may still put the robot somewhere else, because its position is set once it is ready
     * @return true when the robot is ready for START
     */
    public final boolean loopBeforeStart(boolean mayMove) {
        waiting = true;
        loop();
        readyCheck = readyCheck.of(standIn.driveWheels() != null ? standIn.driveWheels() : gyro);
        ready = readyCheck.update(lastLoop, mayMove);
        beingPlaced = mayMove && !ready;
        if (log != null) log.waits(ready);
        return ready;
    }

    /** Stops everything. */
    public final void close() {
        if (scheduler != null) scheduler.cancelAll();
        for (Mechanism m : mechanisms) m.doStop();
        if (drive != null) drive.close();
        if (log != null && log.rows() > 100) {
            // The encoders may well have the motors' other cables, too. That has been said.
            boolean silent = !started || drive.cables.hasOtherCables() || standIn.encoderProblem() == null;
            if (!silent) log.note("warning", standIn.encoderProblem());
            hardware.logs().save("run", log.opMode(), log);
        }
        log = null;
        if (dashboardOn) Dashboard.detach(this);
    }

    /**
     * Says that START has been pressed, so the dashboard may move things.
     *
     * @param exact true if the gyro should calibrate now, in case it could not before. Wait until {@link #isCalibrating}
     *     is false before anything moves.
     */
    public final void started(boolean exact) {
        started = true;
        waiting = beingPlaced = false;
        if (log != null) {
            log.note("START", "");
            if (WarmUp.share() > 0) log.note("warmed up to " + Math.round(100 * WarmUp.share()) + "%", "");
        }
        readyCheck.started(exact);
    }

    /** True while the gyro calibrates, which takes a third of a second. The robot must stand still. */
    public final boolean isCalibrating() {
        return gyro.isCalibrating();
    }

    public final boolean isStarted() {
        return started;
    }

    /** Where the program is, in a few words, for people who watch it on a laptop. */
    public final String stage() {
        return !waiting ? "Running" : notReady != null ? "Not ready" : ready ? "Ready for START" : "WAIT, hands off";
    }

    /** Also shows the {@code @Live} fields of another object, such as an OpMode, on the dashboard. */
    public final void showLive(Object owner) {
        if (liveOwners.isEmpty()) liveOwners.add(this);
        if (!liveOwners.contains(owner)) liveOwners.add(owner);
    }

    /** Objects whose {@code @Live} fields are on the dashboard. */
    public final List<Object> liveOwners() {
        return liveOwners;
    }

    /** Starts a command. */
    public final void run(Command command) {
        scheduler.start(command);
    }

    // ---- Looking at the robot --------------------------------------------------------------------------

    public final Scheduler scheduler() {
        return scheduler;
    }

    public final List<Mechanism> mechanisms() {
        return Collections.unmodifiableList(mechanisms);
    }

    public final TagMap map() {
        return map;
    }

    /** This season's game, or null if the robot was not told. */
    public final Game game() {
        return game;
    }

    public final RobotCalibration calibration() {
        return calibration;
    }

    public final RobotHardware hardware() {
        return hardware;
    }

    /** Saves new calibration on the robot. It is used the next time INIT is pressed. */
    public final void saveCalibration(RobotCalibration newCalibration) {
        calibration = newCalibration;
        hardware.saveCalibration(newCalibration);
    }

    /**
     * Corrects how far the robot thinks it has turned, and saves that on the robot.
     *
     * @param factor how far it really turned, divided by how far it thought, such as 0.998
     */
    public final void correctHeading(double factor) {
        saveCalibration(calibration.withHeadingScale(calibration.headingScale * factor));
        heading.setScale(calibration.headingScale);
    }

    /** Goes by this heading from now on without saving it. Auto Tune tries out that way what it has found. */
    public final void tryHeadingScale(double scale) {
        heading.setScale(scale);
    }

    /** Saves where a camera was found to be, seen from the robot's position. */
    public final void saveCamera(String name, CameraMount found) {
        CameraMount inCode = camerasInCode.get(name);
        saveCalibration(calibration.withCamera(name,
                found.movedBy(-placed.model.pivotForward, -placed.model.pivotLeft), inCode == null ? found : inCode));
    }

    /** Where the robot turns around, in words, or null if that is its position. */
    public final String turningPoint() {
        double forward = placed.model.pivotForward, left = placed.model.pivotLeft;
        if (forward == 0 && left == 0) return null;
        return String.format(Locale.US, "The robot turns around a point %.1f in %s and %.1f in %s its middle.",
                Math.abs(forward), forward < 0 ? "behind" : "in front of", Math.abs(left), left < 0 ? "right of" : "left of");
    }

    public final double length() {
        return length;
    }

    public final double width() {
        return width;
    }

    /** What kind of odometry the robot has. */
    public final String odometryKind() {
        return odometryKind;
    }

    /** The drive motors' names, in the order front left, front right, back left, back right. */
    public final String[] motorNames() {
        return motorNames.clone();
    }

    /** Loops per second. */
    public final double loopRate() {
        return 1 / Math.max(1e-4, loopSeconds);
    }

    /** The slowest recent loop, in milliseconds. */
    public final double slowestLoopMillis() {
        return slowest * 1000;
    }

    /** Where the robot is on the field. Short for {@code drive.pose()}. */
    public final Pose pose() {
        return drive.pose();
    }
}
