package io.github.rejatkrishnan.lodestar;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Scheduler;
import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.control.DriveModel;
import io.github.rejatkrishnan.lodestar.control.Drivetrain;
import io.github.rejatkrishnan.lodestar.control.Tuning;
import io.github.rejatkrishnan.lodestar.dashboard.Dashboard;
import io.github.rejatkrishnan.lodestar.ftc.BlocksRobot;
import io.github.rejatkrishnan.lodestar.ftc.OwnOpMode;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.CrServoIO;
import io.github.rejatkrishnan.lodestar.hardware.DeviceSearch;
import io.github.rejatkrishnan.lodestar.hardware.Devices;
import io.github.rejatkrishnan.lodestar.hardware.EncoderIO;
import io.github.rejatkrishnan.lodestar.hardware.Hub;
import io.github.rejatkrishnan.lodestar.hardware.MotorIO;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.hardware.SensorIO;
import io.github.rejatkrishnan.lodestar.hardware.ServoIO;
import io.github.rejatkrishnan.lodestar.hardware.Storage;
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
import io.github.rejatkrishnan.lodestar.mechanism.Sensor;
import io.github.rejatkrishnan.lodestar.plan.Intake;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.plan.RobotWatcher;
import io.github.rejatkrishnan.lodestar.plan.SeenBall;
import io.github.rejatkrishnan.lodestar.plan.Traffic;
import io.github.rejatkrishnan.lodestar.season.Game;
import java.util.ArrayList;
import java.util.Collection;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Objects;
import java.util.Queue;
import java.util.concurrent.ConcurrentLinkedQueue;
import java.util.concurrent.CopyOnWriteArrayList;
import java.util.function.BooleanSupplier;
import java.util.function.IntConsumer;
import java.util.regex.Pattern;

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
 *         webcam("Webcam 1");
 *         game(new Biobuzz());
 *     }
 * }
 * }</pre>
 *
 * <p>Names in quotes are the ones in the robot configuration on the Driver Station. Motor directions,
 * odometry wheel positions and motor constants are not here because Auto Tune measures them. Where a camera sits that sees
 * AprilTags, "Lodestar 4: Calibrate Camera" finds out.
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

    static final String DRIVE_ENCODERS = "drive encoders";

    /** The drivers hear about a drive motor once it has done nothing for so many seconds, but not about a plug that slips for a moment. */
    private static final double DEAD_FOR = 2;

    /** Milliseconds. One of several short buzzes takes 200. */
    private static final int LONG_BUZZ = 700;

    private String[] motorNames, motorNamesInCode;
    private boolean plainWheels; // instead of mecanum wheels
    private OdometryMaker odometryMaker;
    private String odometryKind = "none";
    private int odometryWheels = -1; // how many, or 0 for a sensor that looks at the floor, or -1 if only the team knows how it works
    private boolean checksCables = true;
    private final List<CameraMaker> cameraMakers = new ArrayList<>();
    private final Map<String, CameraMount> camerasInCode = new HashMap<>();
    private final List<RobotWatcher> ownWatchers = new ArrayList<>(), watchers = new ArrayList<>();
    private Traffic traffic;
    private final List<Mechanism> mechanisms = new ArrayList<>();
    private final Tuning tuning = new Tuning();
    private TagMap map = new TagMap();
    private Game game;
    private double length = 18, width = 18, height; // 0 if nobody has said it
    private double intakeWidth, intakeAt, intakeReaches; // the same
    private boolean measured; // somebody has said how large the robot is
    private boolean hasPages = true; // the team wants to have the dashboard and the other web pages
    private boolean hidden; // the dashboard never hears of this robot, and numbers that somebody has saved there are not for it
    private RobotCalibration written;
    private double[] wheelsAt; // forward wheel left, strafe wheel in front, right-hand forward wheel left
    private double axle = Double.NaN; // of plain wheels, so many inches in front of the robot's middle
    private String wheelsLine; // the line in Robot.java that says so
    private RobotCalibration placed; // the calibration as seen from the robot's position
    private SteadyGyro gyro;
    private ReadyCheck readyCheck;
    private HeadingCorrection heading;
    private StandIn standIn;
    private String notReady;
    private volatile String notSaved; // why some numbers could not be saved, or null
    private RunLog log;
    final List<WatchedServo> servos = new ArrayList<>(); // those of all mechanisms
    private final List<Object> liveOwners = new ArrayList<>();
    private final List<String> warnings = new CopyOnWriteArrayList<>();
    private final Map<String, String> said = new HashMap<>(); // each problem, and how the drivers were told
    private String saidOfCables; // the last thing that they heard about cables that are mixed up
    private boolean saidOfDrive; // that a number for it was none
    private List<Hub> hubs = Collections.emptyList();
    private final Map<Hub, String> saidOfHubs = new HashMap<>(); // the last thing that they heard about each of them
    private final Map<Mechanism, String> saidOfMechanisms = new HashMap<>();
    private Odometry itself; // the odometry, without anything that stands in for it
    boolean practices; // it only warms up for the real robot, which must not hear about it, see WarmUp
    private double odometryWorkedAt;
    private boolean started, waiting, rests, ready, beingPlaced; // it rests once its gyro has calibrated and nobody touches it
    private boolean isAuto; // what comes after START is an autonomous
    private double startedAt;
    private Throwable crash; // that has ended the program
    private OwnOpMode own; // what runs the robot in an OpMode of the team's own, or null
    private Object driver; // the gamepad with the sticks, see driveWith. On a laptop there may be no class for that.
    private Drive.StickDrive sticks;
    private BooleanSupplier steers = () -> false; // somebody pushes one of them
    private IntConsumer blips, buzzes; // on that gamepad: so many short ones, and one of so many milliseconds. Or null
    private String statusLine;
    private double statusAt = Double.NEGATIVE_INFINITY;

    /**
     * The first loops of a program may take ten times as long as later ones, because the app still loads what they need. A robot that drives by
     * itself would get far off its path meanwhile. So an autonomous waits for so many loops, and until the robot has practiced once, see
     * {@link WarmUp}. If START comes before that, it waits at most so many seconds longer.
     */
    private static final int FIRST_LOOPS = 25;
    private static final double WAITS_FOR_THEM = 5;

    /** When the team's code is busy with something else for so many seconds, nobody asks the sticks any more. Then a driver has let go. */
    private static final double LETS_GO = 0.3;

    /** Drivers hear about code that keeps the robot waiting for longer than this. And after so long, it may well never look after the robot. */
    private static final double TOO_LONG = 0.25, FORGOTTEN = 3;

    private final Object working = new Object(); // whoever reads the robot's sensors or moves it holds this meanwhile
    private final Relay relay = new Relay(working);
    private volatile boolean open; // between connect and close
    private volatile double aloneFor; // so many seconds have passed since the program, or START, was there. 0 while the program is there
    private volatile boolean withoutProgram; // a loop is going on right now, and the program knows nothing about it
    private volatile Mechanism updating; // the one whose turn it is right now
    private String busyWith; // the command that the program does not come back from, or null if it is other code
    private Mechanism busyIn; // the mechanism in whose update() that is, or null
    private final Queue<Command> askedFor = new ConcurrentLinkedQueue<>(); // by a mechanism, in a loop without the program
    private boolean senseAgain, saidThatItWaited, saidThatItNeverEnds;
    private Throwable failure; // of a loop without the program, and the program has not heard about it yet
    private boolean halted; // everything is off, and the program will hear about it

    private RobotHardware hardware;
    private RobotCalibration calibration;
    private Scheduler scheduler;
    private Clock clock;
    private double lastLoop, sinceLastLoop, loopSeconds = 0.01, slowest, allWorkedAt; // the last one: when no drive motor was dead
    private int loops;

    // ---- Describing the robot ------------------------------------------------------------------------

    /**
     * The four drive motors of a robot with mecanum wheels, by their names in the robot configuration. If you are not sure which one is where,
     * guess: with odometry wheels, Auto Tune finds that out. For a robot with plain wheels, write {@link #tank} instead.
     */
    protected final void motors(String frontLeft, String frontRight, String backLeft, String backRight) {
        motorNames = motorNamesInCode = new String[] {frontLeft, frontRight, backLeft, backRight};
        plainWheels = false;
    }

    /**
     * For a robot with plain wheels instead of mecanum wheels: the two drive motors, by their names in the robot configuration. Each of them turns
     * the wheels on its side. Two of the four wheels may be omni wheels, and that is the better way to build it: then it turns easily.
     *
     * <p>Such a robot can't slide to the side. So it turns toward where it goes and drives there ahead or backward, whichever is quicker.
     * Everything else works as with mecanum wheels.
     */
    protected final void tank(String left, String right) {
        tank(left, right, left, right);
    }

    /** The same with four drive motors. */
    protected final void tank(String frontLeft, String frontRight, String backLeft, String backRight) {
        motors(frontLeft, frontRight, backLeft, backRight);
        plainWheels = true;
    }

    /**
     * Where the axle of the rubber wheels is, for a robot with omni wheels at one end. Such a robot doesn't turn around its middle, but
     * around the point halfway between its two rubber wheels. With this line, the middle of the robot is what counts, as with mecanum
     * wheels: for the places that you write into your programs, and for the room that the robot needs around it.
     *
     * <p>You can leave it out if you say with {@link #odometryWheelsAt} where the odometry wheels are. If all wheels are made of rubber, nobody
     * knows exactly where the robot turns around, because that depends on its weight. So leave it out there, and say where the odometry wheels are.
     *
     * @param forward inches the axle is IN FRONT of the middle of the robot; negative if it is behind
     */
    protected final void axleAt(double forward) {
        axle = forward;
    }

    /** So many inches a robot with plain wheels turns around in front of its middle, as {@link #axleAt} says. 0 if it doesn't. */
    public final double turnsAround() {
        return Double.isNaN(axle) ? 0 : axle;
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
     * encoder cables of all drive motors have to be plugged in.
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

    /**
     * A USB webcam that looks for AprilTags. Nobody has to measure where it sits: run "Lodestar 4: Calibrate Camera" once, and the robot
     * finds that out by itself. Until then it does not use this camera.
     */
    protected final void webcam(String name) {
        webcam(name, CameraMount.unmeasured());
    }

    /** A USB webcam that looks for AprilTags. Call it again for a second camera. */
    protected final void webcam(String name, CameraMount mount) {
        camerasInCode.put(name, mount);
        cameraMakers.add((h, c, m) -> h.webcam(name, calibrated(c, name, mount), m));
    }

    /** The same for a Limelight 3A. Set its pipeline 0 to AprilTags with full 3D switched on. */
    protected final void limelight(String name) {
        limelight(name, CameraMount.unmeasured());
    }

    /** A Limelight 3A that looks for AprilTags. Set pipeline 0 to AprilTags with full 3D switched on. */
    protected final void limelight(String name, CameraMount mount) {
        camerasInCode.put(name, mount);
        cameraMakers.add((h, c, m) -> h.limelight(name, calibrated(c, name, mount), m));
    }

    /** Something that sees other robots, such as a distance sensor. A webcam that sees the floor needs no line of its own for that. */
    protected final void robotWatcher(RobotWatcher own) {
        ownWatchers.add(own);
    }

    /** Everything that can see other robots right now: the cameras that see the floor, and what the team has added. */
    public final List<RobotWatcher> robotWatchers() {
        List<RobotWatcher> all = new ArrayList<>();
        findWatchers(all);
        return all;
    }

    /** All of them hear of START, even a camera that is still on its way up. */
    private void tellWatchers() {
        for (RobotWatcher own : ownWatchers) own.matchStarted();
        for (TagCamera camera : drive.cameras()) if (camera.robots() != null) camera.robots().matchStarted();
    }

    private void findWatchers(List<RobotWatcher> all) {
        all.clear();
        all.addAll(ownWatchers);
        if (drive == null) return;
        List<TagCamera> cameras = drive.cameras();
        for (int i = 0; i < cameras.size(); i++) {
            RobotWatcher w = cameras.get(i).mount().measured ? cameras.get(i).robots() : null;
            if (w != null && w.sees()) all.add(w);
        }
    }

    /**
     * The other robots that this one has seen, for example with a webcam that also sees the floor. Without anything that sees them, it stays
     * empty. This keeps a robot out of their way:
     *
     * <pre>{@code robot.drive.avoid(robot.traffic().soon(0.6));}</pre>
     */
    public final Traffic traffic() {
        return traffic;
    }

    /**
     * The balls of this season's game that a webcam has seen on the floor. It has to be level enough to see that, just as for other robots. The
     * robot begins to look for balls when its program calls this the first time.
     *
     * <pre>{@code for (SeenBall ball : robot.seenBalls()) telemetry.addData(ball.kind.name, "%.0f, %.0f", ball.x, ball.y);}</pre>
     */
    public final List<SeenBall> seenBalls() {
        return traffic.balls();
    }

    /**
     * The balls that should be in the robot now: a webcam has seen them, and then the robot has driven over them with its intake. A ball that turns
     * up again right afterwards doesn't count. That is a guess. It is better with a {@link Sensor} in the robot that says {@code countsBalls()} or
     * {@code atBall(...)}. What only the sensor has seen is in this list, too, but nobody knows what kind of ball it is.
     *
     * <p>Say {@link #emptied} once they have been launched.
     */
    public final List<SeenBall> ballsInside() {
        return traffic.inside();
    }

    /** Tells the robot that it has no balls any more, see {@link #ballsInside}. */
    public final void emptied() {
        traffic.emptied();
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

    /**
     * The same, with the height of the highest part of the robot while it drives. The lower it is, the more room it has where it drives
     * through under something, such as the HIVEs of BIOBUZZ. Without a height, it takes itself for as tall as the rules allow.
     */
    protected final void size(double lengthInches, double widthInches, double heightInches) {
        size(lengthInches, widthInches);
        height = heightInches;
    }

    /**
     * How many inches the intake is wide, if it is in front of the robot. The robot drives over balls with it, see {@link Drive#overBalls}. Without
     * this, it is taken to be 4 inches narrower than the robot. It is better to say a little less than too much.
     */
    protected final void intakeWidth(double inches) {
        intakeWidth(inches, 0);
    }

    /** The same for an intake on another side: 0 degrees is in front, 90 on the robot's left side, and 180 behind. */
    protected final void intakeWidth(double inches, double degrees) {
        intakeWidth = inches;
        intakeAt = degrees;
    }

    /**
     * How far the intake reaches. Switch the robot off and push a small ball straight into the intake, until that touches it. So many inches is the
     * middle of the ball in front of the robot then, or behind the robot's front edge if this is below 0. Without this, the robot takes it to be
     * right below that edge. If the intake is on another side, measure it there.
     */
    protected final void intakeReaches(double inches) {
        intakeReaches = inches;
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

    /**
     * Keeps Lodestar's web pages closed. The rules of a competition want that, but "Lodestar 6: Web Pages On or Off" on the Driver Station does
     * without any change in the code. Numbers that somebody has saved on the dashboard count with either of them.
     */
    protected final void noDashboard() {
        hasPages = false;
    }

    /**
     * Never stops the robot to find out whether its cables are mixed up. This is only for a robot that does that again and again although
     * they are not.
     */
    protected final void noCableCheck() {
        checksCables = false;
    }

    /** Runs without the dashboard and what somebody has saved there, whatever the robot's own class says. For tests and the simulator. */
    public final void hideDashboard() {
        hidden = true;
    }

    /** False if the team has switched the web pages off in its code. */
    public final boolean hasDashboard() {
        return hasPages && !hidden;
    }

    // ---- In an OpMode of your own ---------------------------------------------------------------------

    /**
     * Gets the robot ready in an OpMode that you have written in your own way, for driver control. The robot goes on from where the last
     * OpMode has ended. After this, call {@link #update} over and over.
     *
     * <pre>{@code
     * public class MyDriverControl extends OpMode {
     *     private final Robot robot = new Robot();
     *
     *     public void init() {
     *         robot.init(this);
     *         robot.driveWith(gamepad1);
     *     }
     *
     *     public void init_loop() {
     *         robot.update();
     *     }
     *
     *     public void loop() {
     *         robot.update();
     *         // your own code
     *     }
     * }
     * }</pre>
     *
     * <p>{@code LodestarAuto} and {@code LodestarTeleOp} do this by themselves.
     */
    public final void init(OpMode opMode) {
        init(opMode, null);
    }

    /**
     * The same for an autonomous.
     *
     * @param start where the middle of the robot is, and where it faces, when the match starts. Until START you may move the robot. Once
     *     nobody touches it any more, it takes this as its position
     */
    public final void init(OpMode opMode, Pose start) {
        if (scheduler != null) {
            throw new IllegalStateException("This " + getClass().getSimpleName() + " has been in use before. Each OpMode needs a new one: "
                    + "private final " + getClass().getSimpleName() + " robot = new " + getClass().getSimpleName() + "();");
        }
        own = new OwnOpMode(this, opMode, start);
        if (notReady != null) show(notReady); // nobody knows what the team's own screen says
        for (String problem : own.problems()) warn(problem);
    }

    private OwnOpMode own(String method) {
        if (own != null) return own;
        throw new IllegalStateException("Call robot.init(this) before robot." + method + ". In a LodestarAuto or a LodestarTeleOp, you need"
                + " neither of them.");
    }

    /**
     * Reads the sensors, runs the commands and moves the robot. In an {@code OpMode}, call it once in {@code init_loop()} and once in
     * {@code loop()}. In a {@code LinearOpMode}, call it in every loop that you write.
     *
     * <p>If your code does something else for a while, for example because it sleeps, the robot goes on by itself: it stays on its path,
     * and its lifts and launchers do what they were told. But no command begins or ends until the next update, and after 0.3 seconds the
     * robot stops following the sticks.
     *
     * @return false when the OpMode has to end, so a {@code LinearOpMode} may say {@code while (robot.update()) { ... }}
     */
    public final boolean update() {
        return own("update()").update();
    }

    /**
     * For a {@code LinearOpMode}: waits for START as {@code waitForStart()} does. Meanwhile the robot gets ready, and says so on the Driver
     * Station.
     */
    public final void waitForStart() {
        own("waitForStart()").waitForStart();
    }

    /**
     * For a {@code LinearOpMode}: starts a command, and comes back when it has ended.
     *
     * <pre>{@code
     * robot.runAndWait(robot.drive.follow(toHive));
     * robot.runAndWait(robot.launcher.spinUp(2600));
     * }</pre>
     */
    public final void runAndWait(Command command) {
        own("runAndWait(...)").runAndWait(command);
    }

    /** For a {@code LinearOpMode}: use this instead of {@code sleep}. The robot goes on with everything else, such as holding its place. */
    public final void waitSeconds(double seconds) {
        own("waitSeconds(...)").waitSeconds(seconds);
    }

    /**
     * One line for the Driver Station. Before START it says whether the robot is ready, and after that where it is.
     *
     * <pre>{@code telemetry.addLine(robot.status());}</pre>
     */
    public final String status() {
        if (notReady != null) return notReady;
        if (!started) {
            return ready ? "READY. Press START." : rests ? "WAIT a moment. The robot has just been switched on, and its app is still loading."
                    : "WAIT. Hands off the robot, so that its gyro can calibrate.";
        }
        if (drive.isLost()) return "The robot does not know where it is" + (drive.cameras().isEmpty() ? "." : " until its camera sees tags.");
        double now = clock.seconds();
        if (now - statusAt > 0.1) { // putting a line together takes a hub a while, and nobody reads more of them
            Pose p = pose();
            statusLine = String.format(Locale.US, "x %.1f  y %.1f  heading %.1f, %.0f loops per second", p.x, p.y, p.headingDegrees(), loopRate());
            statusAt = now;
        }
        return statusLine;
    }

    /**
     * Drives with a gamepad: left stick moves, right stick turns. It goes back to the driver whenever no other drive command is running.
     * Moving a stick also cancels a drive command that is running, even if your program asks for it in every loop. Call this once during INIT.
     *
     * <p>Up on the stick is away from the red driver, unless you change it with {@code driverFacing}. With plain wheels, up is always where the
     * front of the robot points.
     */
    public final Drive.StickDrive driveWith(Gamepad gamepad) {
        if (gamepad == driver) return sticks; // somebody calls this in every loop
        driver = gamepad;
        sticks = drive.sticks(() -> -gamepad.left_stick_y, () -> -gamepad.left_stick_x, () -> -gamepad.right_stick_x).driverFacing(90);
        scheduler.whenIdle(drive, sticks);
        steers = () -> Math.abs(gamepad.left_stick_x) > 0.25 || Math.abs(gamepad.left_stick_y) > 0.25 || Math.abs(gamepad.right_stick_x) > 0.25;
        scheduler.when(steers)
                .onPress(() -> {
                    if (!(scheduler.using(drive) instanceof Drive.StickDrive)) scheduler.takeOver(drive);
                });
        blips = gamepad::rumbleBlips;
        buzzes = gamepad::rumble;
        // The driver feels it when the odometry fails. The Driver Station says what to do.
        scheduler.when(() -> odometryProblem() != null).onPress(() -> buzz(3));
        scheduler.when(drive::hasRefused).onPress(() -> buzz(1));
        scheduler.when(drive::isWaiting).onPress(() -> buzz(2)); // somebody is in the way, see FindWay.safe
        return sticks;
    }

    /** Whether somebody pushes a stick of the gamepad of {@link #driveWith} right now. */
    public final boolean isSteered() {
        return steers.getAsBoolean();
    }

    /** Lets the gamepad of {@link #driveWith} buzz so many times. In an autonomous, nothing happens. */
    public final void buzz(int times) {
        if (blips != null) blips.accept(times);
    }

    /** One long buzz in the gamepad of {@link #driveWith}, for good news: the intake is full, or all balls are launched. */
    public final void longBuzz() {
        if (buzzes != null) buzzes.accept(LONG_BUZZ);
    }

    /** Seconds since START, or 0 before that. */
    public final double secondsSinceStart() {
        return started ? clock.seconds() - startedAt : 0;
    }

    // ---- Running -------------------------------------------------------------------------------------

    /** Finds every device and gets ready. {@code LodestarAuto}, {@code LodestarTeleOp} and {@link #init} call this. */
    public final void connect(RobotHardware from) {
        BlocksRobot fromBlocks = this instanceof BlocksRobot ? (BlocksRobot) this : null;
        if (!practices) Words.robotIsIn(fromBlocks != null ? fromBlocks.program() : null);
        if (motorNames == null) {
            throw new IllegalStateException("Call motors(...) or tank(...) in the constructor of your Robot class.");
        }
        if (odometryMaker == null) {
            throw new IllegalStateException(
                    "Call pinpoint(...), otos(...), twoWheels(...), threeWheels(...) or driveEncoders() in the constructor of your"
                            + " Robot class.");
        }
        if (!practices) WarmUp.withPlainWheels(plainWheels);
        hardware = from;
        warnings.clear();
        clock = from.clock();
        load(from);
        scheduler = new Scheduler(clock);
        DeviceSearch search = new DeviceSearch();
        servos.clear();
        for (Mechanism m : mechanisms) search.in(() -> m.doConnect(devicesFor(m, from), calibration.mechanisms.get(m.name())));
        placed = aroundTheMiddle(from);
        List<TagCamera> cameras = new ArrayList<>();
        for (CameraMaker c : cameraMakers) search.in(() -> cameras.add(c.make(from, placed, map)));
        itself = search.find(() -> odometryMaker.make(from, placed));
        Drivetrain wheels = search.find(() -> from.drivetrain(motorNames, placed.motorReversed));
        search.end();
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
        drive = new Drive(wheels, hasTwoMotors(), standIn, knownWheels, encoders, spare, cameras, map, placed, tuning, clock, from.remembers());
        standIn.compareWith(drive.follower().freeRobot());
        drive.scheduler = scheduler;
        hubs = from.hubs();
        if (measured) {
            drive.length = length;
            drive.width = width;
        }
        drive.obstacles = obstacles();
        traffic = new Traffic(drive.obstacles, game == null ? Collections.emptyList() : game.solids(), Game.FIELD_WALL);
        Intake intake = new Intake(length, width, intakeWidth, intakeAt, intakeReaches);
        traffic.robotIs(length, width, intake);
        if (game != null) traffic.looksForBalls(game.balls());
        for (Mechanism m : mechanisms) if (m instanceof Sensor) countsWith((Sensor) m);
        drive.intake = intake;
        drive.traffic = traffic;
        notReady = from.isSimulated() ? null : whyNotReady(calibration);
        drive.trusted = notReady == null;
        if (notReady == null && calibration.outdated && !from.isSimulated()) {
            warn("Auto Tune measures more exactly than it did when it tuned this robot. Run it again.");
        }
        if (fromBlocks != null && fromBlocks.isOutdated()) {
            warn("You have changed \"" + fromBlocks.program() + "\" since it ran the last time. Press INIT for it once, so that your other"
                    + " programs know about it.");
        }
        lastLoop = clock.seconds();
        loops = 0;
        slowest = 0;
        aloneFor = 0;
        senseAgain = saidThatItWaited = saidThatItNeverEnds = halted = false;
        updating = null;
        failure = crash = null;
        askedFor.clear();
        scheduler.tellTurns(new Scheduler.Turns() {
            @Override
            public boolean take() {
                return takeTurn();
            }

            @Override
            public void giveBack(boolean toOurs) {
                giveBackTurn(toOurs);
            }
        });
        drive.lock = working;
        open = true;
        started = waiting = rests = ready = beingPlaced = isAuto = false;
        said.clear();
        saidOfCables = null;
        saidOfDrive = false;
        saidOfHubs.clear();
        saidOfMechanisms.clear();
        log = from.logs() == null ? null : new RunLog(Dashboard.opMode(), this);
        scheduler.watch(log);
        for (String problem : problems()) if (log != null) log.note("warning", problem);
        if (liveOwners.isEmpty()) liveOwners.add(this);
        if (!hidden) Dashboard.attach(this);
    }

    /** Before START there is time enough to ask it in each loop, and somebody may push balls in by hand. */
    private void countsWith(Sensor sensor) {
        if (sensor.ball() < 0 || sensor.isTooSlow()) return;
        traffic.countsWith(new Traffic.BallSensor() {
            @Override
            public boolean sees(boolean soon) {
                return soon || !started ? sensor.sees() : sensor.saw();
            }

            @Override
            public void seems(String wrong) {
                sensor.seems(wrong);
            }
        }, sensor.ball());
    }

    /** Looks up how the robot is tuned. {@link #connect} does that, too, but whoever only draws paths needs no more than this. */
    public final void load(Storage from) {
        calibration = from.loadCalibration();
        if (calibration == null) calibration = written != null ? written : RobotCalibration.untuned();
        if (calibration.model.plain != plainWheels) calibration = calibration.withOtherWheels(plainWheels);
        tuning.staysDownUpTo(calibration.hardestPush);
        if (motorNamesInCode != null) motorNames = calibration.motorsOf(motorNamesInCode);
    }

    /**
     * The same devices, with the battery's voltage at every moment. The wheels change it long before it is read again. And the log gets to know
     * what each servo is told.
     */
    private Devices devicesFor(Mechanism mechanism, RobotHardware from) {
        return new Devices() {
            @Override
            public MotorIO motor(String name) {
                return from.motor(name);
            }

            @Override
            public ServoIO servo(String name) {
                return watch(new WatchedServo(name, mechanism, from.servo(name), null));
            }

            @Override
            public CrServoIO crServo(String name) {
                return watch(new WatchedServo(name, mechanism, null, from.crServo(name)));
            }

            @Override
            public SensorIO sensor(String name) {
                return from.sensor(name);
            }

            @Override
            public EncoderIO encoder(String name) {
                return from.encoder(name);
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
                return from.remembers();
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

    private WatchedServo watch(WatchedServo servo) {
        servos.add(servo);
        return servo;
    }

    /** Why this robot must not drive by itself with that calibration, in words, or null if they fit together. */
    public final String whyNotReady(RobotCalibration its) {
        if (!its.tuned) return "This robot has not been tuned. Run \"Lodestar 1: Auto Tune\" first.";
        if (its.model.plain != plainWheels) {
            return "The robot was tuned with " + (plainWheels ? "mecanum" : "plain") + " wheels, and " + Words.robot() + " now says that it has "
                    + (plainWheels ? "plain" : "mecanum") + " ones. Run \"Lodestar 1: Auto Tune\" again.";
        }
        String before = its.odometry;
        if (before != null && !before.equals(odometryKind)) {
            return "The robot was tuned with " + before + " odometry, and " + Words.robot() + " now says " + odometryKind
                    + ". Run \"Lodestar 1: Auto Tune\" again.";
        }
        // Older files do not say what the odometry was, but two of three wheels are never in one place.
        if (before == null && odometryKind.equals("three wheels")
                && Math.abs(its.pods.forwardLeft - its.pods.forwardRightLeft) < 3) {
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
        if (!Double.isNaN(axle) && !plainWheels) {
            throw new IllegalStateException(Words.code("axleAt(...)", "lodestar.MyRobot.axleAt") + " is only for a robot with plain wheels instead of"
                    + " mecanum wheels. Such a robot has " + Words.code("tank(...)", "lodestar.MyRobot.tank") + " instead of "
                    + Words.code("motors(...)", "lodestar.MyRobot.motors") + " in " + Words.robot() + ".");
        }
        if (!calibration.tuned) return calibration;
        if (!Double.isNaN(axle) && (wheelsAt == null || from.isSimulated())) return calibration.turningAround(axle, 0);
        if (wheelsAt == null || from.isSimulated()) return calibration;
        double forward = wheelsAt[1] - calibration.pods.strafeForward;
        double left = wheelsAt[0] - calibration.pods.forwardLeft;
        if (wheelsAt.length > 2) left = (left + wheelsAt[2] - calibration.pods.forwardRightLeft) / 2;
        if (Math.abs(forward) > (plainWheels ? Math.max(4, length / 2 + 1) : 4) || Math.abs(left) > 2.5) {
            warn(String.format(Locale.US, "%s in %s is not used, because Auto Tune found %s %.1f inches to the side and %.1f"
                    + " inches to the front or back of there. Right of and behind the middle are negative numbers.",
                    Words.code(wheelsLine, "lodestar.MyRobot.odometryAt"), Words.robot(), odometryKind.equals("OTOS") ? "it" : "the wheels",
                    Math.abs(left), Math.abs(forward)));
            return calibration;
        }
        return calibration.turningAround(forward, left);
    }

    /**
     * Goes on from where the last program ended, if it ended no longer ago than this. The robot then knows where it stands, and its lifts,
     * arms and turrets know where they are. {@code LodestarTeleOp} calls this.
     */
    public final void resume(double seconds) {
        if (!hardware.remembers()) return; // this one stands in for the robot that has run the last program
        drive.resume(seconds);
        for (Mechanism m : mechanisms) m.doResume(seconds);
        traffic.resume(seconds);
        if (game != null) game.resume(seconds);
    }

    /** Reads the sensors, runs the commands and moves the robot. Called over and over. */
    public final void loop() {
        boolean ours = takeTurn();
        try {
            runsLoop();
        } finally {
            giveBackTurn(ours);
        }
    }

    private void runsLoop() {
        senseAgain = false;
        synchronized (working) {
            drive.loopsAgain();
            if (!readSensors()) return;
        }
        // Whatever the team has written runs without the lock. So if it takes its time, the robot can go on meanwhile.
        if (!hidden) Dashboard.beforeCommands(this);
        while (!askedFor.isEmpty()) scheduler.start(askedFor.poll());
        scheduler.update();
        if (!saidThatItNeverEnds && scheduler.neverEnds() != null) sayThatItNeverEnds();
        if (!isUpToDate()) return;
        partEnds();
        for (int i = 0; i < mechanisms.size(); i++) {
            updating = mechanisms.get(i);
            giveBackTurn(false);
            updating.doUpdate(sinceLastLoop);
            if (!isUpToDate()) return;
        }
        updating = null;
        synchronized (working) {
            drives();
        }
    }

    /**
     * Comes back once nobody else runs a loop. If somebody did until now, everything has moved on, so this reads the sensors again.
     *
     * @return false if the program has to stop
     */
    private boolean isUpToDate() {
        takeTurn();
        if (!senseAgain) return true;
        senseAgain = false;
        synchronized (working) {
            return readSensors();
        }
    }

    /** @return false if the program has to stop */
    private boolean readSensors() {
        if (log != null) log.loopBegins(clock.seconds());
        hardware.beginLoop();
        drive.sense();
        tuning.spareWheels(standIn.sparesWheels());
        // The SDK interrupts this thread when the program has to stop. After that it hands over zeros instead of
        // readings, so nothing may act on them.
        if (Thread.currentThread().isInterrupted()) return false;
        sayWhatIsWrong();
        double now = clock.seconds();
        if (game != null) game.sees(drive.placedSightings(), now);
        findWatchers(watchers);
        traffic.look(watchers, now, drive.pose(), drive.localization().isGuess());
        double dt = now - lastLoop;
        lastLoop = now;
        if (loops++ > 5) {
            loopSeconds += 0.05 * (dt - loopSeconds);
            slowest = Math.max(slowest * 0.995, dt);
        }
        partEnds();
        sinceLastLoop = dt;
        return true;
    }

    /** The last part of a loop, after the mechanisms. */
    private void drives() {
        partEnds();
        double load = 0;
        for (int i = 0; i < mechanisms.size(); i++) {
            double its = mechanisms.get(i).load();
            if (Double.isFinite(its)) load += its; // a mistake in one mechanism must not stop the wheels
        }
        drive.act(load);
        partEnds();
        // While the odometry calibrates its gyro, the robot stands still. That is no failure.
        int read = itself.isCalibrating() ? 1 : standIn.readFailed() ? 0 : standIn.isNeeded() ? 2 : 1;
        if (log != null) log.add(lastLoop, read, gyro.errorDegrees(), waiting);
        if (!hidden) Dashboard.afterLoop(this);
    }

    // ---- While the team's code is busy with something else ----------------------------------------------

    /**
     * Runs a loop if the team's code keeps the robot waiting, for example because it sleeps. The robot stays on its path then, and its
     * mechanisms go on. But commands are the team's code, so none of them begins or ends meanwhile. Another thread calls this over and over.
     *
     * @param mayMove false once somebody has pressed STOP. If the program takes its time to end, this switches everything off
     * @return false once the robot is closed, so nobody has to look after it any more
     */
    public final boolean goOnAlone(boolean mayMove) {
        double gone = relay.goneFor(clock.seconds());
        if (gone == 0 || !open || own == null && !started) return open;
        synchronized (working) {
            if (!open || halted || !relay.takesOver()) return open;
            if (aloneFor == 0) {
                busyWith = scheduler.working();
                busyIn = updating;
            }
            aloneFor = started ? Math.min(gone, clock.seconds() - startedAt) : gone;
            withoutProgram = true;
            try {
                if (mayMove) loopAlone();
                else halt();
            } catch (RuntimeException | Error e) { // the program will hear about it, see takeTurn
                failure = e;
                halt();
            } finally {
                withoutProgram = false;
            }
        }
        return open;
    }

    private void loopAlone() {
        if (own == null) {
            loop(true);
            return;
        }
        own.loop(true);
        if (aloneFor < FORGOTTEN || !started || saidThatItWaited) return;
        String waits = own.waitsForUpdate(Math.round(FORGOTTEN) + " seconds");
        if (waits == null) return;
        warn(waits);
        saidThatItWaited = true;
    }

    /** Switches everything off, although the program goes on. */
    private void halt() {
        halted = true;
        drive.off();
        stopMechanisms();
    }

    /** For so many seconds, the robot has gone on without the team's code. 0 while that runs. */
    public final double isAloneFor() {
        return aloneFor;
    }

    /** For internal use: one loop. {@code alone} means that the team's code is busy with something else. */
    public final void loop(boolean alone) {
        if (!alone) {
            loop();
        } else if (readSensors()) {
            boolean forLong = aloneFor > LETS_GO;
            drive.goesOnAlone(forLong);
            partEnds();
            for (int i = 0; i < mechanisms.size(); i++) mechanisms.get(i).doUpdateAlone(sinceLastLoop, forLong);
            drives();
        }
    }

    /** True for a mechanism that asks for something in a loop that the program knows nothing about. */
    private boolean isInLoopAlone() {
        return withoutProgram && Thread.holdsLock(working);
    }

    /**
     * For internal use: the program's own thread calls this before Lodestar does something with the robot. It comes back once nobody else runs
     * a loop any more.
     *
     * @return what {@link #giveBackTurn} needs after that
     */
    public final boolean takeTurn() {
        boolean ours = relay.isInOurs();
        if (!isInLoopAlone() && relay.comesBack()) isBack();
        return ours;
    }

    /** For internal use: from here on, the program goes on with Lodestar's own code if this is true, or else with that of the team. */
    public final void giveBackTurn(boolean toOurs) {
        if (!isInLoopAlone()) relay.goesOn(toOurs);
    }

    /** The program is back, and the robot has gone on without it until now. */
    private void isBack() {
        senseAgain = true;
        halted = false;
        double missed = aloneFor;
        aloneFor = 0;
        Throwable e = failure;
        failure = null;
        if (e instanceof Error) throw (Error) e;
        if (e != null) throw (RuntimeException) e;
        if (missed > TOO_LONG && started && !saidThatItWaited && !scheduler.isWorkingItOut()) sayThatItWaited(missed);
    }

    private void sayThatItNeverEnds() {
        warn("\"" + scheduler.neverEnds() + "\" is started again in every loop, so it never gets any further. Start a sequence only once, for"
                + " example with gamepad1.aWasPressed(), or when your program goes on to its next state.");
        saidThatItNeverEnds = true;
    }

    private void sayThatItWaited(double missed) {
        if (Hub.fault(hubs) != null) return; // whoever asks a hub that does not answer has to wait
        String seconds = String.format(Locale.US, "%.1f seconds", missed);
        if (busyIn != null) {
            warn("update() of \"" + busyIn.name() + "\" took " + seconds + ". It runs in every loop, so it has to return right away. Take"
                    + " sleep(...) and loops that wait out of it.");
        } else if (busyWith != null) {
            warn("The command \"" + busyWith + "\" took " + seconds + " for one step. No other command could begin or end meanwhile. Commands must"
                    + " not wait. Take sleep(...) out, and put waitSeconds(...) into a sequence instead.");
        } else if (drive.letGo) {
            warn("Nobody has looked at the sticks for " + seconds + ", so the robot has stopped. Don't use sleep(...) or loops that wait in"
                    + (own != null ? " driver control." : " everyLoop() and show()."));
        } else if (own == null) {
            warn(seconds + " passed between two loops. No command could begin or end meanwhile. Don't use sleep(...) or loops that wait in"
                    + " everyLoop() and show().");
        } else {
            return; // a program that goes one line after another may do that
        }
        saidThatItWaited = true;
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
            problem = "The " + (hasTwoMotors() ? dead == 0 ? "left" : "right" : DriveWheelOdometry.NAMES[dead]) + " drive motor (\"" + name
                    + "\") does nothing. Check its cable, and that its wheel sits tight. Until it works again, "
                    + (hasTwoMotors() ? "paths can't go on." : "the robot drives with the other three.");
            sayOnce(problem, problem);
        }
        String why = notSaved;
        if (why != null) {
            notSaved = null;
            sayOnce(why, "Not saved: " + why);
        }
        if (drive.headingLost) {
            problem = "Lodestar no longer knows which way the robot faces. \"Forward\" on the stick is now the robot's own front.";
            sayOnce(problem, problem);
        }
        if (drive.misled != null && !saidOfDrive) {
            saidOfDrive = true;
            warn(drive.misled);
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

    /**
     * Keeps the numbers of a mechanism as they are now, also while the robot is switched off, just as "Save on robot" does on the dashboard.
     * They count until somebody changes them there or in the code.
     */
    public final void saveNumbers(Mechanism its) {
        Dashboard.save(this, its.name(), why -> notSaved = why);
    }

    /** Everything that is wrong right now, in words. */
    public final List<String> problems() {
        List<String> all = new ArrayList<>(warnings);
        if (notReady != null && !all.contains(notReady)) all.add(notReady);
        String camera = cameraProblem();
        if (camera != null) all.add(camera);
        if (drive.misled != null && !saidOfDrive) all.add(drive.misled);
        for (Mechanism m : mechanisms) if (m.problem() != null && !all.contains(m.problem())) all.add(m.problem());
        return all;
    }

    /** What is wrong with a camera, or null. While people still carry the robot around, what it sees proves nothing. */
    public final String cameraProblem() {
        String first = drive.silentCamera();
        if (first == null) first = drive.cameraToCalibrate();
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
        return loopBeforeStart(mayMove, false);
    }

    /** For internal use: the same. {@code alone} means that the team's code is busy with something else. */
    public final boolean loopBeforeStart(boolean mayMove, boolean alone) {
        waiting = !started;
        loop(alone);
        synchronized (working) {
            if (started) return ready; // somebody has pressed START while the program was busy in the middle of this loop
            readyCheck = readyCheck.of(standIn.driveWheels() != null ? standIn.driveWheels() : gyro);
            rests = readyCheck.update(lastLoop, mayMove);
            ready = rests && hasLoaded();
            beingPlaced = mayMove && !ready;
            if (log != null) log.waits(ready);
            return ready;
        }
    }

    /** Stops everything. */
    public final void close() {
        synchronized (working) {
            open = false;
            if (failure != null) warn("The program has ended after an error. " + whatHappened(failure)); // and it has never come back to hear that
            failure = null;
            end();
        }
    }

    private void end() {
        if (scheduler != null) ends("the commands", scheduler::cancelAll);
        if (isAuto && traffic != null && hardware.remembers()) traffic.leavesBalls();
        stopMechanisms();
        if (drive != null) ends("the drive", drive::close);
        if (log != null && log.rows() > 100 && !hasDoneNothing()) {
            // The encoders may well have the motors' other cables, too. That has been said.
            boolean silent = !started || drive.cables.hasOtherCables() || standIn.encoderProblem() == null;
            if (!silent) log.note("warning", standIn.encoderProblem());
            hardware.logs().save("run", log.opMode(), log);
        }
        log = null;
        if (!hidden) Dashboard.detach(this);
    }

    /** Somebody has stopped the program before START, and all was well. */
    private boolean hasDoneNothing() {
        List<String> wrong = problems();
        wrong.remove(notReady);
        return waiting && crash == null && wrong.isEmpty();
    }

    private void stopMechanisms() {
        for (Mechanism m : mechanisms) ends("\"" + m.name() + "\"", m::doStop);
    }

    /** Ends one part of the robot. A mistake in somebody's own code for that must not keep the rest from ending. */
    private void ends(String what, Runnable how) {
        try {
            how.run();
        } catch (RuntimeException e) {
            warn("An error came up when " + what + " had to stop. " + whatHappened(e));
        }
    }

    /** For internal use: somebody has pressed a button of a gamepad, or let go of it. The log has that, too. */
    public final void pressed(String gamepad, String button, boolean down) {
        if (log != null) log.pressed(gamepad, button, down);
    }

    /** For internal use: a mistake in somebody's code ends the program. The Driver Station shows that anyway, and now the log has it, too. */
    public final void crashed(Throwable why) {
        synchronized (working) {
            if (log != null && why != crash) log.note("warning", "The program ended with an error. " + whatHappened(why));
            crash = why;
        }
    }

    /** What the names of classes begin with that no team has written. */
    private static final Pattern NOT_THEIRS = Pattern.compile("(java|javax|jdk|sun|libcore|dalvik|android|kotlin|com\\.qualcomm"
            + "|org\\.firstinspires\\.ftc\\.(robotcore|ftccommon)|io\\.github\\.rejatkrishnan\\.lodestar)\\.");

    /** FIRST's app says which block it was, in words for people who don't write any Java. */
    private static final String BLOCKS = "com.google.blocks.";

    /** For internal use: what went wrong, and where in the team's own code. */
    public static String whatHappened(Throwable why) {
        StackTraceElement[] stack = why.getStackTrace();
        if (stack.length > 0 && stack[0].getClassName().startsWith(BLOCKS) && why.getMessage() != null) return why.getMessage();
        StringBuilder all = new StringBuilder(why.getClass().getSimpleName());
        for (StackTraceElement each : stack) {
            if (each.getFileName() == null || NOT_THEIRS.matcher(each.getClassName()).lookingAt()) continue;
            all.append(" in ").append(each.getFileName()).append(", line ").append(each.getLineNumber());
            break;
        }
        return why.getMessage() == null ? all.toString() : all + ": " + why.getMessage();
    }

    /**
     * Says that START has been pressed, so the dashboard may move things.
     *
     * @param exact true for an autonomous. Its gyro should calibrate now, in case it could not before. Wait until {@link #isCalibrating}
     *     is false before anything moves.
     */
    public final void started(boolean exact) {
        synchronized (working) {
            started = true;
            isAuto = exact;
            startedAt = clock.seconds();
            tellWatchers();
            aloneFor = 0; // before START, the program may take its time
            waiting = beingPlaced = false;
            if (log != null) {
                log.note("START", "");
                if (WarmUp.share() > 0) log.note("warmed up to " + Math.round(100 * WarmUp.share()) + "%", "");
            }
            readyCheck.started(exact);
            if (exact && game != null) {
                drive.staysOutOf(game.offLimits(drive.pose()));
                game.matchBegins();
            }
        }
    }

    /**
     * True while the robot must stand still, because its gyro calibrates, which takes a third of a second. If START comes right after the robot
     * has been switched on, an autonomous also waits until the app has loaded what it takes to drive.
     */
    public final boolean isCalibrating() {
        return gyro.isCalibrating() || isAuto && !hasLoaded() && clock.seconds() < startedAt + WAITS_FOR_THEM;
    }

    private boolean hasLoaded() {
        return loops > FIRST_LOOPS && !WarmUp.isLoading();
    }

    public final boolean isStarted() {
        return started;
    }

    /** Where the program is, in a few words, for people who watch it on a laptop. */
    public final String stage() {
        return !waiting ? "Running" : notReady != null ? "Not ready" : ready ? "Ready for START" : rests ? "WAIT, still loading" : "WAIT, hands off";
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

    /** Starts a command. In an OpMode of your own, one that drives waits for START. */
    public final void run(Command command) {
        if (scheduler == null) {
            throw new IllegalStateException("The robot is not connected yet. In an OpMode of your own, call robot.init(this) first.");
        }
        if (isInLoopAlone()) {
            askedFor.add(command);
            return;
        }
        boolean ours = takeTurn();
        try {
            if (own != null) own.startsCommand();
            scheduler.start(command);
        } finally {
            giveBackTurn(ours);
        }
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

    /**
     * Takes the encoder of each drive motor for that of another wheel from now on, without saving it, see {@link DriveWheelOdometry#goBy}. Auto Tune
     * has found out that the motors have each other's names.
     */
    public final void tryEncodersAt(int[] ports) {
        if (itself instanceof DriveWheelOdometry) ((DriveWheelOdometry) itself).goBy(ports);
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

    /** How tall it is in inches, or 0 if nobody has said that. */
    public final double height() {
        return height;
    }

    /** What stands on the field, as far as it is in the way of a robot of this height. */
    public final List<Obstacle> obstacles() {
        return game == null ? Collections.emptyList() : height > 0 ? game.obstacles(height) : game.obstacles();
    }

    /** What kind of odometry the robot has. */
    public final String odometryKind() {
        return odometryKind;
    }

    /** The drive motors' names, in the order front left, front right, back left, back right, as far as Auto Tune knows. */
    public final String[] motorNames() {
        return motorNames.clone();
    }

    /** The order in which Robot.java says them. */
    public final String[] motorNamesInCode() {
        return motorNamesInCode.clone();
    }

    /** True for a robot with plain wheels, and false for one with mecanum wheels. */
    public final boolean hasPlainWheels() {
        return plainWheels;
    }

    /** True if one motor turns both wheels on a side. */
    private boolean hasTwoMotors() {
        return motorNames[0].equals(motorNames[2]) && motorNames[1].equals(motorNames[3]);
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
