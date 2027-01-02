package io.github.rejatkrishnan.lodestar;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Newest;
import io.github.rejatkrishnan.lodestar.command.Scheduler;
import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.control.DriveModel;
import io.github.rejatkrishnan.lodestar.control.Drivetrain;
import io.github.rejatkrishnan.lodestar.control.MotorDriver;
import io.github.rejatkrishnan.lodestar.control.PathFollower;
import io.github.rejatkrishnan.lodestar.control.QuickTimes;
import io.github.rejatkrishnan.lodestar.control.Tuning;
import io.github.rejatkrishnan.lodestar.control.WheelSolver;
import io.github.rejatkrishnan.lodestar.control.WiringCheck;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.localization.CameraReport;
import io.github.rejatkrishnan.lodestar.localization.DriveWheelOdometry;
import io.github.rejatkrishnan.lodestar.localization.Odometry;
import io.github.rejatkrishnan.lodestar.localization.PoseEstimator;
import io.github.rejatkrishnan.lodestar.localization.SpareGyro;
import io.github.rejatkrishnan.lodestar.localization.TagCamera;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.localization.TagSighting;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.path.PathEvent;
import io.github.rejatkrishnan.lodestar.path.PathSample;
import io.github.rejatkrishnan.lodestar.plan.Bump;
import io.github.rejatkrishnan.lodestar.plan.BrakeAssist;
import io.github.rejatkrishnan.lodestar.plan.Intake;
import io.github.rejatkrishnan.lodestar.plan.Jolt;
import io.github.rejatkrishnan.lodestar.plan.Lead;
import io.github.rejatkrishnan.lodestar.plan.Lookout;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.plan.Passing;
import io.github.rejatkrishnan.lodestar.plan.RobotWatcher;
import io.github.rejatkrishnan.lodestar.plan.SeenBall;
import io.github.rejatkrishnan.lodestar.plan.Traffic;
import io.github.rejatkrishnan.lodestar.plan.WayFinder;
import io.github.rejatkrishnan.lodestar.plan.WayToBalls;
import io.github.rejatkrishnan.lodestar.season.Game;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.concurrent.CopyOnWriteArrayList;
import java.util.function.DoubleSupplier;
import java.util.function.IntSupplier;
import java.util.function.Predicate;
import java.util.function.Supplier;
import java.util.function.ToDoubleFunction;

/**
 * The drivetrain: knows where the robot is and drives it where you say.
 *
 * <pre>{@code
 * drive.follow(path)          // follow a path
 * drive.findWayTo(24, 36, 90) // find a way to a spot from wherever the robot is, around everything on the field
 * drive.goTo(24, 36, 90)      // go straight there, whatever is in between
 * drive.turnTo(45)            // turn on the spot
 * drive.pose()                // where the robot is now
 * }</pre>
 */
public final class Drive {
    /** The filter of the last OpMode, which knows where the robot is and how its cameras sit, and when it last had news. */
    private static PoseEstimator remembered;
    private static double rememberedAt;

    /** The odometry did not answer at the end of the last OpMode, and something else has counted in its place. */
    private static boolean wasReplaced;

    /** What the last OpMode knew about the cables, and the tuning that it went by. */
    private static WiringCheck rememberedCables;
    private static String rememberedTuning;

    private final Drivetrain wheels;
    private final Odometry odometry;
    private final List<TagCamera> cameras;
    private final TagMap map;
    private final Clock clock;
    private final DriveModel model;
    private final boolean[] currentUnknown;
    private final Tuning tuning;
    private final boolean remembers; // the next program may know what this one has learned
    private final PathFollower follower;
    private PoseEstimator estimator;
    private final List<TagSighting> sightings = new ArrayList<>(), placed = new ArrayList<>();
    private final double[] sent = {9, 9, 9, 9};
    private boolean tellAll; // the next powers, even if they are the same, because some motors have not heard the last ones
    private final double[] really = new double[4]; // what they really get, NaN for one that is off
    private final double[] heardAt = new double[4], lostPowerAt = new double[4]; // about their hubs
    private double deafSince = Double.NaN; // since when some of them don't hear the robot, NaN if all do
    private double hearsWellAt; // from then on, they have heard it for long enough

    /** So many seconds after a driver has let go of the sticks, the robot may still roll, but nobody wants it to go anywhere any more. */
    private static final double LET_GO = 0.3;

    /** A hub switches its motors off when it has heard nothing for so many seconds. */
    private static final double SWITCHES_OFF = 2.5;

    /** A loop that takes longer than so many seconds is held up by something. A robot that got nowhere meanwhile isn't stuck. */
    private static final double HELD_UP = 0.1;

    /** What the robot does while some motors don't hear it, and until so many seconds after that, says nothing about its wheels. */
    private static final double LEARNS_AFTER = 0.15;

    /** A change of a wheel's power that is smaller than this waits. The wheels' friction is about three times as much. */
    private static final double SMALLEST_CHANGE = 0.03;

    /** When somebody or a camera corrects the robot's heading by more radians than this, it does not turn back to where it wanted to face. */
    private static final double SURPRISE = 0.1;

    /** A camera that has sent no picture for so many seconds has a loose cable. For its first one, it gets longer. */
    private static final double SILENT = 2, COMES_UP = 6;

    /**
     * When it turns next to a wall, the robot leaves so many inches between its corners and the wall, and up to so many more because it may
     * be off. If it seems to be so many inches too far outside, its coordinates don't count from the middle of the field.
     */
    private static final double CLEAR = 0.5, CLEAR_AT_MOST = 2.5, OUTSIDE = 12;

    /**
     * To work out a way takes a hub a few loops. The robot goes on along its old one meanwhile, so the new one begins where it will be by then. It
     * counts on the longest that it took lately, and at most on so many seconds. Each time that is quicker counts this share.
     */
    private static final double TAKES_AT_MOST = 0.4, QUICKER = 0.1;

    /**
     * If the robot is more than so many inches beside its new way by then, because it took longer, it works that out again. One that turns off by
     * more than that angle begins where the robot could stop, and the robot may be so many inches past that.
     */
    private static final double MISSED = 1, TURNS_OFF = Math.toRadians(45), PAST = 2;

    /** So many inches before the end of a leg, the robot hasn't turned for the next one yet. */
    private static final double TINY = 1e-6;

    /** Its new way goes on from the old one only if the robot already faces so well where it begins, in radians. */
    private static final double FACES = 0.35;

    private final WheelSolver byStick; // works out what the wheels have to do for a driver
    private final MotorDriver[] drivers = MotorDriver.forWheels();

    private final SpareGyro spare;
    final WiringCheck cables;
    private final double[] ports = new double[4]; // what the motors got, in the order of their names

    private final double createdAt;
    private double lookedAt, sensedAt; // when the odometry was asked last, and when it has answered last
    private double volts, voltsNow; // the battery's last reading, and what it is by now
    private final List<Path> planned = new CopyOnWriteArrayList<>(); // the dashboard may look at them from another thread
    private final List<TagSighting> recentSightings = new ArrayList<>();
    private int inView;
    private double inViewAt = -1;
    private boolean useCameras = true;

    /** False while the robot's tuning does not fit the robot. It then only follows the sticks. */
    boolean trusted = true;

    /** How often somebody has said where the robot is or which way it faces. */
    int placings;

    /** Runs the commands that drive. The robot sets it. */
    Scheduler scheduler;

    /** Whoever changes something here holds this meanwhile. The robot holds it, too, while it runs a loop. */
    Object lock = new Object();

    /** The robot has stopped although the driver has a stick pushed, because nobody has asked the sticks for a while. */
    boolean letGo;

    private boolean looping; // false until the program's first loop, while it still says what it wants
    private boolean isLeft; // nobody has asked the sticks for a while, see goesOnAlone
    private boolean brakes; // it stops until it knows its way
    private double takes; // so many seconds it may take until it knows a new way
    private Pose placeSaid; // or null if nobody has called setPose

    private boolean told; // somebody has said where the robot is or which way it faces
    private boolean assumed; // nobody has, so it is taken to face the same way as the driver
    private double refusedAt = Double.NEGATIVE_INFINITY;
    private boolean nowhere; // somebody has said that the robot is at a place that is none
    String misled; // which of the team's numbers was none, in words, or null

    private Supplier<double[]> own; // where the wheels' powers come from while the team's code makes them
    private boolean byHand;
    private boolean staying; // it holds the place where it was when it was told to
    private double handForward, handLeft, handTurn;

    private Twist arrives; // how fast the robot should be in this loop, when the odometry only knows how far it has come. Otherwise null

    /** True while the driver's sticks count from the robot's own front because nothing knows its heading any more. */
    boolean headingLost;

    /** The drive motor whose current the robot asked for in this loop, or -1, and the answer in amps. */
    int asked = -1;
    double drew;

    /** The robot's size in inches, or 0 if nobody has said how large it is, and what stands on the field. */
    double length, width;
    List<Obstacle> obstacles = Collections.emptyList();
    Intake intake; // where balls get in

    /** Where the other robots are, as far as anybody knows. */
    Traffic traffic;

    private List<Obstacle> avoided = Collections.emptyList(); // what else the team wants to stay away from
    private List<Obstacle> met = Collections.emptyList(); // what else has stood in the robot's way, on the way that it is on now
    private List<Obstacle> offLimits = Collections.emptyList(); // and where the robot has no business in this program
    private double looksAt = Double.NaN; // since when it stands and looks at another robot that is in its way, or NaN
    private WayFinder wayFinder; // null as long as nobody wants to know
    private Passing passing; // it knows the same things

    /** How often a robot that finds its own way has looked for another one on the way, and why it did that the last time. */
    int newWays;
    String whyNewWay;

    /** How often the robot has taken its place from a wall, and by how many inches and degrees it was off the last time. */
    int wallsTouched;
    double offAtWall, turnedAtWall;

    private final Supplier<double[]> pushing = this::straightOn;
    private final double[] straightOn = new double[4];
    private double pushForward, pushLeft, pushMore; // in/s, and in volts for the right wheels

    private double lockedHeading = Double.NaN;
    private double turnReleasedAt = -1, stickMovedAt = -1;

    /**
     * @param spare a second gyro for when the odometry fails
     * @param odometryWheels how many there are, 0 for a sensor that looks at the floor, or -1 if nobody knows what the odometry goes by
     * @param encoders the odometry itself if it goes by the encoders of the drive motors, or null
     * @param remembers true if the next program may know what this one has learned
     * @param twoMotors true if one motor turns both wheels on a side
     */
    Drive(Drivetrain wheels, boolean twoMotors, Odometry odometry, int odometryWheels, DriveWheelOdometry encoders, SpareGyro spare,
            List<TagCamera> cameras, TagMap map, RobotCalibration calibration, Tuning tuning, Clock clock, boolean remembers) {
        this.wheels = wheels;
        this.odometry = odometry;
        this.spare = spare;
        this.cameras = cameras;
        this.map = map;
        this.model = calibration.model;
        currentUnknown = calibration.currentUnknown;
        this.tuning = tuning;
        this.clock = clock;
        this.remembers = remembers;
        this.follower = new PathFollower(model, tuning);
        follower.asks(this::hasRoomToTurn);
        this.byStick = new WheelSolver(model);
        cables = new WiringCheck(model, tuning, calibration.motorReversed, Math.max(0, odometryWheels), calibration.pods, spare.gyro(),
                encoders, twoMotors);
        if (twoMotors) follower.hasTwoMotors();
        if (remembers) remember(calibration);
        if (odometryWheels < 0 || !calibration.tuned) cables.switchOff();
        else if (encoders != null) encoders.leavesCablesToOthers();
        if (!calibration.tuned) follower.trustsMotors();
        volts = voltsNow = wheels.voltage();
        odometry.update();
        createdAt = lookedAt = sensedAt = clock.seconds();
        estimator = new PoseEstimator();
        estimator.reset(Pose.ZERO, odometry.pose(), sensedAt);
        estimator.guess();
    }

    /** The motors still have the cables that the last OpMode found, unless Auto Tune has run since then. */
    private void remember(RobotCalibration calibration) {
        String itsTuning = calibration.toText();
        if (itsTuning.equals(rememberedTuning)) cables.goOnFrom(rememberedCables, Clock.SYSTEM.seconds() - rememberedAt);
        rememberedCables = cables;
        rememberedTuning = itsTuning;
    }

    // ---- Where the robot is --------------------------------------------------------------------

    /** Where the robot is on the field. */
    public Pose pose() {
        return estimator.pose();
    }

    /** Robot-frame velocity: forward, left, counter-clockwise. */
    public Twist velocity() {
        return follower.velocity();
    }

    /** Says where the robot is. Use it once at the start of a match. Null changes nothing. */
    public void setPose(Pose pose) {
        if (pose == null || !isPlace(pose, "The place in setPose(...)")) {
            isNowhere(pose == null);
            return;
        }
        synchronized (lock) {
            double before = pose().heading;
            estimator.reset(pose, odometry.pose(), clock.seconds());
            placeSaid = pose;
            placed(before);
        }
    }

    /** Somebody has said that the robot is at a place that is none. If nobody has said anything better, it must not drive anywhere. */
    private void isNowhere(boolean isNull) {
        if (placeSaid != null) return;
        nowhere = true;
        synchronized (lock) {
            if (!isNull) estimator.guess(); // where the last OpMode ended is not where this one was meant to begin
            else if (estimator.isGuess() && misled == null) misled = "setPose(...) got null, so nobody has said where the robot is.";
        }
    }

    /** Where {@link #setPose} has put the robot in this OpMode, or null if nobody has called that. */
    public Pose placeSaid() {
        return placeSaid;
    }

    /** Says which way the robot faces, in degrees. Where it is stays as it was, only less sure, so a camera may correct it. */
    public void setHeading(double degrees) {
        if (!isNumber(degrees, "The heading in setHeading(...)")) return;
        synchronized (lock) {
            Pose p = pose();
            boolean guessed = estimator.isGuess();
            estimator.reset(Pose.of(p.x, p.y, degrees), odometry.pose(), clock.seconds(), 12, Math.toRadians(6));
            if (guessed) estimator.guess();
            placed(p.heading);
        }
    }

    /** @param facedBefore the heading that the robot was thought to have until now */
    private void placed(double facedBefore) {
        told = true;
        placings++;
        odometry.placed();
        cables.placed();
        Pose now = estimator.pose();
        spare.set(now.heading);
        lockedHeading = Double.NaN;
        // A robot that has arrived holds its place. It should not turn only because somebody says that it has faced another way all along.
        boolean holds = follower.mode() != PathFollower.Mode.IDLE && follower.isDone();
        if (holds && Math.abs(Angles.wrap(now.heading - facedBefore)) > SURPRISE) follower.hold(now, clock.seconds());
    }

    /** Inches from the robot to a point on the field. */
    public double distanceTo(Vec2 point) {
        return pose().distanceTo(point);
    }

    /**
     * Degrees that the robot would have to turn to face a point on the field: above 0 to the left, below 0 to the right. A turret that follows this
     * always points there, however the robot drives:
     *
     * <pre>{@code robot.turret.follow(() -> robot.drive.directionTo(goal))}</pre>
     */
    public double directionTo(Vec2 point) {
        Pose here = pose();
        return Math.toDegrees(Angles.wrap(here.angleTo(point) - here.heading));
    }

    /** Turns camera corrections on or off. They are on by default when the robot has a camera. */
    public void useCameras(boolean use) {
        useCameras = use;
    }

    /**
     * True while nobody knows where the robot is: no {@link #setPose}, no OpMode just before this one, and no tags seen yet.
     * {@link #pose} then counts from (0, 0). Driving by hand works, but commands that drive to a place do nothing. A robot without a
     * camera could not find out, so for that one this is only true if {@link #setPose} got no place.
     */
    public boolean isLost() {
        return estimator.isGuess() && (nowhere || useCameras && !cameras.isEmpty());
    }

    /** False if the robot would drive to the wrong place: its tuning does not fit, or nobody knows where it is. */
    private boolean canFindPlaces() {
        if (trusted && !isLost()) return true;
        refuses();
        return false;
    }

    /** Whether the team's code has given a number that something can be done with. After a division by zero it may not be. */
    private boolean isNumber(double value, String what) {
        if (Math.abs(value) < Double.MAX_VALUE) return true;
        if (misled == null) misled = Lodestar.notANumber(what, value);
        return false;
    }

    /** The same for a place on the field. */
    private boolean isPlace(Pose p, String what) {
        return isNumber(p.x + p.y + p.heading, what);
    }

    /** A command does not do what it is for. The driver feels that, see {@link #hasRefused}. */
    void refuses() {
        refusedAt = clock.seconds();
    }

    /** True if somebody has said where the robot is, or a camera has found out, and it can drive to a place. */
    boolean knowsItsPlace() {
        return trusted && !estimator.isGuess();
    }

    /** True for a moment after a command that drives to a place has done nothing, see {@link #isLost}. */
    public boolean hasRefused() {
        return clock.seconds() - refusedAt < 0.3;
    }

    /** The pose filter, for telemetry. */
    public PoseEstimator localization() {
        return estimator;
    }

    /**
     * Where the robot was at the end of the last OpMode, or null if that was more than {@code seconds}
     * ago or the app has restarted since.
     */
    public static Pose rememberedPose(double seconds) {
        double age = Clock.SYSTEM.seconds() - rememberedAt;
        return remembered != null && age >= 0 && age < seconds ? remembered.pose() : null;
    }

    /**
     * Carries on from where the robot was at the end of the last OpMode, unless that was more than {@code seconds} ago. It also
     * keeps what it has learned about its cameras.
     */
    public void resume(double seconds) {
        if (rememberedPose(seconds) == null) return;
        estimator = remembered;
        estimator.goOn(wasReplaced ? null : odometry.movedMeanwhile(), odometry.pose(), clock.seconds());
        placed(estimator.pose().heading);
    }

    // ---- Driving -------------------------------------------------------------------------------

    /**
     * Follows a path. Finishes when the robot arrives, then keeps holding the end of the path until
     * another drive command starts. Commands added with {@code doAt} run along the way and are stopped
     * when the path ends.
     */
    public Command follow(Path path) {
        if (planned.size() < 60 && !planned.contains(path)) planned.add(path);
        follower.getReady(path, voltage()); // so that nothing slow is left to do when the match starts
        return new FollowCommand(path).named("follow " + path);
    }

    /**
     * True while a command takes the robot somewhere: from {@code robot.run(robot.drive.follow(path))} until it has arrived, or until
     * something else stops it. Not while it only holds its place, and not while a driver has the sticks.
     */
    public boolean isBusy() {
        return scheduler.isBusy(this);
    }

    /** Goes straight to a spot: x and y in inches, heading in degrees. {@link #findWayTo} goes around what stands on the field. */
    public Command goTo(double x, double y, double headingDegrees) {
        return goTo(Pose.of(x, y, headingDegrees));
    }

    /**
     * Goes straight to a pose from wherever the robot is, turning on the way. There is no path to plan
     * and nothing in the way is avoided, as {@link #findWayTo} does. It then holds that pose until another drive
     * command starts or the driver moves a stick.
     *
     * <p>With plain wheels, the robot turns toward that place, drives there ahead or backward, and turns again. Its corners need room for
     * that, so {@link #findWayTo} is better for places near a wall.
     */
    public Command goTo(Pose target) {
        return goTo(() -> target).named("go to " + target).doing(target.x, target.y, target.heading);
    }

    /** Goes to a pose that is worked out when the command starts. If that turns out to be null, there is nowhere to go, and the command ends. */
    public Command goTo(Supplier<Pose> target) {
        return new GoCommand(target) {
            @Override
            boolean goes(Pose there) {
                follower.hold(there, clock.seconds());
                return true;
            }
        }.named("go to");
    }

    /**
     * Drives to a place around everything that stands on the field, such as the HIVE and the FLOWERs. The robot finds a quick way there by
     * itself when the command starts, from wherever it is, also while it already drives. When something pushes it far away from this way,
     * it finds a new one.
     *
     * <pre>{@code when(() -> gamepad1.x).onPress(robot.drive.findWayTo(44, -12.75, 180));}</pre>
     *
     * <p>It stays 3 inches away from everything, and closer only where there is less room. So {@code size(...)} in Robot.java has to be
     * right. {@link #avoid} tells it about more things. When it runs into another robot, it goes around that, but it doesn't look out for them.
     * There are two more ways to deal with them:
     *
     * <pre>{@code
     * robot.drive.findWayTo(44, -12.75, 180).safe()       // stops for robots that a camera sees, or goes around them
     * robot.drive.findWayTo(44, -12.75, 180).aggressive() // pushes them out of its way
     * }</pre>
     *
     * <p>x and y are in inches, and the heading in degrees.
     */
    public FindWay findWayTo(double x, double y, double headingDegrees) {
        return findWayTo(Pose.of(x, y, headingDegrees));
    }

    /** Drives to a place around everything that stands on the field, see {@link #findWayTo(double, double, double)}. */
    public FindWay findWayTo(Pose target) {
        if (isPlace(target, PLACE)) canGoTo(target);
        FindWay way = findWayTo(() -> target);
        way.is = "find way to " + target;
        way.named(way.is);
        return way.there(target.x, target.y, target.heading);
    }

    /** The same to a place that is worked out when the command starts. If that turns out to be null, there is nowhere to go, and it ends. */
    public FindWay findWayTo(Supplier<Pose> target) {
        if (!looping) wayFinder().getReady(); // so that less is left to do when the match starts
        FindWay way = new FindWay(target);
        way.named(way.is);
        return way;
    }

    /**
     * Drives over balls that a webcam sees, so that they get into the robot, until so many of them are in it. The robot chooses the order by itself,
     * and from where it drives over each ball. It goes around everything that stands on the field, and around the balls that it must not take. It
     * stops for other robots, or takes another ball first.
     *
     * <pre>{@code
     * robot.drive.overBalls(ball -> ball.kind == Biobuzz.POLLEN, 4).with(intake.in())
     * }</pre>
     *
     * <p>The intake has to run meanwhile, because this only drives. Say in Robot.java how wide it is, with {@code intakeWidth(inches)}. It takes a
     * webcam that sees the floor, see {@code docs/cameras.md}. When the robot knows of no ball, it goes where it hasn't looked for some lately, again
     * and again, unless it has taken two or more by then. So an autonomous needs {@code .timeout(seconds)}.
     *
     * @param which the balls that the robot may take. It drives around all others
     * @param until it ends once so many are in the robot, see {@link LodestarRobot#ballsInside}
     */
    public OverBalls overBalls(Predicate<SeenBall> which, int until) {
        return overBalls(which, () -> until - traffic.holds());
    }

    /** The same for a robot that knows better how many balls it can take. Once that is 0, this ends. */
    public OverBalls overBalls(Predicate<SeenBall> which, IntSupplier more) {
        if (!looping) wayFinder().getReady();
        return new OverBalls(which, more);
    }

    /**
     * About how many seconds {@link #findWayTo} takes from one place, where the robot stands, to another one, or infinity if there is no way.
     * On average it is less than a tenth of a second off, if nothing holds the robot up.
     */
    public double secondsBetween(Pose from, Pose to) {
        return secondsBetween(from, to, false);
    }

    /**
     * The same for {@link FindWay#safe}, if that is how the robot will drive. It also stops to look around where no camera has looked lately. How
     * often, nobody knows before, so that isn't in here. On average it takes a third longer for that, and sometimes twice as long.
     */
    public double secondsBetween(Pose from, Pose to, boolean safe) {
        WayFinder finder = wayFinder();
        if (safe) {
            Lookout lookout = newLookout(length > 0 ? length : LARGEST, width > 0 ? width : LARGEST);
            lookout.ask();
            finder = finder.with(lookout);
        }
        return finder.seconds(from, to, model, tuning, volts);
    }

    /** The same from where the robot is now. */
    public double secondsTo(Pose place) {
        return secondsBetween(pose(), place);
    }

    /**
     * How many inches the robot still has to drive to a place, if it goes straight there. One with plain wheels may have nothing left to
     * drive although its middle isn't there yet, because it only has to turn on the spot.
     */
    public double inchesTo(Pose place) {
        return away(pose(), place);
    }

    /**
     * True while the robot stands in front of another one that is in its way, or beside its goal because another one stands there. It waits until
     * that is gone, see {@link FindWay#safe}.
     */
    public boolean isWaiting() {
        return follower.waits() || looksAt > 0;
    }

    /**
     * What {@link #findWayTo} stays away from, besides what the game has put on the field. For example, this keeps it out of a corner where
     * another robot parks:
     *
     * <pre>{@code robot.drive.avoid(Obstacle.box("partner", -72, -72, -48, -48));}</pre>
     *
     * <p>Each call replaces everything from the one before. Without anything in it, there is only the game's own again.
     *
     * <p>A robot that is on its way minds that, too. When one of these things stands in its way now, it finds another way. If there is
     * none, it stops in front of it, and waits 3 seconds for it to go away.
     */
    public void avoid(Obstacle... things) {
        synchronized (lock) {
            List<Obstacle> all = new ArrayList<>();
            for (Obstacle o : things) {
                if (isNumber(o.x + o.y + o.halfX + o.halfY + o.radius, "The place of " + o.name + " in avoid(...)")) all.add(o);
            }
            avoided = all;
            wayFinder = null;
        }
    }

    /** What {@link #findWayTo} stays away from besides the game's own: what {@link #avoid} names, and what stood in the way of this drive. */
    public List<Obstacle> avoided() {
        List<Obstacle> all = new ArrayList<>(avoided);
        all.addAll(met);
        return all;
    }

    private static final String PLACE = "The place to drive to";

    /** For a robot whose size nobody has said, in inches. No robot may be larger. */
    private static final double LARGEST = 18;

    /**
     * To turn on the spot, it needs so many inches of room around it, and this share of how unsure it is of its place, up to so many inches. When one
     * of its corners passes one of something else, there is much less room for a moment than right before and after that. So it looks so many times
     * in each {@link Lookout#EACH_HEADING}.
     */
    private static final double TURNING = 0.5, UNSURE = 0.33, UNSURE_AT_MOST = 1;
    private static final int CORNERS = 3;

    private double roomForTurning() {
        return TURNING + Math.min(UNSURE_AT_MOST, UNSURE * estimator.positionUncertainty());
    }

    private WayFinder wayFinder() {
        synchronized (lock) {
            if (wayFinder != null) return wayFinder;
            List<Obstacle> all = new ArrayList<>(obstacles);
            all.addAll(avoided);
            boolean known = length > 0 && width > 0;
            double sizeX = known ? length : LARGEST, sizeY = known ? width : LARGEST;
            passing = new Passing(sizeX, sizeY, Game.FIELD_WALL, all);
            return wayFinder = ways(new WayFinder(sizeX, sizeY, Game.FIELD_WALL, all, offLimits));
        }
    }

    /** Who finds ways for this robot, which may have plain wheels. */
    public final WayFinder ways(WayFinder finder) {
        return model.plain ? finder.onPlainWheels(model.pivotForward) : finder;
    }

    /**
     * The robot is on a way that it has found by itself. Where it would pass something very closely, it slows down: another robot may have pushed
     * it off its way, or there was only a narrow one.
     */
    private void passesSlowly() {
        Passing its;
        synchronized (lock) {
            wayFinder(); // the team may just have named other things
            its = passing;
        }
        follower.goesAtMost(its.fastest(follower.path(), follower.distanceAlongPath(), pose(), follower.brake()));
    }

    /** Says where the robot has no business in this program. It only goes there if somebody sends it there. */
    void staysOutOf(List<Obstacle> places) {
        offLimits = places;
        wayFinder = null;
    }

    /** Whether nothing stands where the robot should go. */
    private boolean canGoTo(Pose place) {
        String there = wayFinder().whatIsAt(place);
        if (there != null && misled == null) misled = PLACE + ", " + place + ", is in " + there + ". So findWayTo(...) doesn't go there.";
        return there == null;
    }

    /**
     * Turns on the spot to face a heading in degrees. Right at a wall of the field there is no room for the corners of the robot. If
     * Robot.java says with {@code size(...)} how large it is, it moves away from the wall as far as they need.
     *
     * <p>With plain wheels it can't move to the side, so it first drives a few inches ahead or back there, and stays where it has turned.
     */
    public Command turnTo(double headingDegrees) {
        return turn(from -> Math.toRadians(headingDegrees)).named("turn to " + headingDegrees).doing(headingDegrees);
    }

    /** Turns on the spot to face a point on the field. At a wall it makes room for its corners, as {@link #turnTo} does. */
    public Command face(Vec2 point) {
        return turn(from -> faces(from, point)).named("face " + point).doing(point.x, point.y);
    }

    /**
     * Where it has to look from there to face a point, in radians. With plain wheels its middle swings around while it turns, and the point
     * between its wheels doesn't.
     */
    private double faces(Pose from, Vec2 point) {
        if (!model.plain) return from.angleTo(point);
        double c = Math.cos(from.heading), s = Math.sin(from.heading);
        double dx = point.x - from.x - model.pivotForward * c + model.pivotLeft * s;
        double dy = point.y - from.y - model.pivotForward * s - model.pivotLeft * c;
        return Math.atan2(dy, dx) + Math.asin(Math.max(-1, Math.min(1, model.pivotLeft / (Math.hypot(dx, dy) + 1e-6))));
    }

    /** Turns on the spot, or after a few inches straight ahead or back if the robot has plain wheels and no room for its corners. */
    private Command turn(ToDoubleFunction<Pose> heading) {
        return new GoCommand(() -> turned(pose(), heading)) {
            private int tries, round;

            @Override
            boolean goes(Pose there) {
                tries = round = 0;
                double turn = Angles.wrap(there.heading - pose().heading), first;
                if (model.plain && Math.abs(turn) > PathFollower.EITHER_WAY) {
                    // At a wall, there may only be room on one side.
                    round = turn < 0 ? -1 : 1;
                    first = makesRoom(heading, round);
                    double other = makesRoom(heading, -round), further = PER_RADIAN * 2 * (Math.PI - Math.abs(turn));
                    if (Double.isNaN(first) ? !Double.isNaN(other) : Math.abs(other) + further < Math.abs(first)) {
                        first = other;
                        round = -round;
                    }
                } else {
                    first = makesRoom(heading, 0);
                }
                if (Double.isNaN(first)) {
                    Pose room = roomToTurn(pose(), 0, false);
                    if (room == null || !setsOutFor(turned(room, heading))) follower.hold(there, clock.seconds());
                } else if (first == 0) {
                    follower.hold(there, clock.seconds());
                } else {
                    Lead makesRoom = Lead.straight(pose(), first);
                    follower.follow(makesRoom.stopThenTurn(turned(makesRoom.end, heading)), clock.seconds(), volts);
                }
                follower.turnsRound(round);
                return true;
            }

            /** One of its corners may touch something that nobody expected there. Then it goes a little to where that pushes it, and turns there. */
            @Override
            protected void run() {
                int way = follower.isPushedOff();
                if (way != 0 && tries < FEELS_FOR_ROOM) {
                    tries++;
                    if (round != 0 && Math.abs(follower.turnLeft()) > PathFollower.EITHER_WAY) { // it tries the other way around
                        round = -round;
                        follower.hold(turned(pose(), heading), clock.seconds());
                    } else {
                        Lead makesRoom = Lead.straight(pose(), way * MAKES_ROOM);
                        follower.follow(makesRoom.stopThenTurn(turned(makesRoom.end, heading)), clock.seconds(), volts);
                    }
                } else if (model.plain && follower.mode() == PathFollower.Mode.HOLD && !follower.isDone()
                        && Math.abs(follower.positionError()) > SLID_AWAY) {
                    follower.hold(turned(pose(), heading), clock.seconds()); // it turns wherever it is now
                } else {
                    return;
                }
                follower.turnsRound(round);
            }
        };
    }

    /** If something pushes one of its corners away while it turns, it goes so many inches the same way, and no more than so many times. */
    private static final double MAKES_ROOM = 3;
    private static final int FEELS_FOR_ROOM = 4;

    /** To turn further by one radian takes about as long as to go so many inches and to stop there. */
    private static final double PER_RADIAN = 6;

    /** A robot that has slid by more than so many inches while it turns doesn't go back for that. It only has to face the right way. */
    private static final double SLID_AWAY = 0.7;

    /** How many inches it has to go straight on for that, see {@link Passing#makesRoom}. */
    private double makesRoom(ToDoubleFunction<Pose> heading, int round) {
        if (!model.plain || estimator.isGuess()) return 0;
        Passing its;
        synchronized (lock) {
            wayFinder(); // the team may just have named other things
            its = passing;
        }
        return its.makesRoom(pose(), at -> turned(at, heading).heading, round, model.pivotForward, model.pivotLeft, GOES_AWAY);
    }

    /** The robot turned until it faces as it has to where it is then. */
    private Pose turned(Pose here, ToDoubleFunction<Pose> heading) {
        Pose p = here;
        for (int i = 0; i < 3; i++) p = turned(here, heading.applyAsDouble(p)); // from the place where it turns
        return p;
    }

    /** The robot turned to this heading where it stands, or a few inches further from a wall that its corners would touch. */
    private Pose turned(double heading) {
        return turned(pose(), heading);
    }

    /** The same for a robot that stands somewhere else. */
    private Pose turned(Pose p, double heading) {
        if (model.plain) return onThePointItTurnsAround(p, heading);
        if (length == 0 || estimator.isGuess()) return new Pose(p.x, p.y, heading);
        double turn = Angles.wrap(heading - p.heading), roomX = Game.FIELD_WALL, roomY = Game.FIELD_WALL;
        for (int i = 0; i <= 12; i++) {
            double h = p.heading + turn * i / 12, c = Math.abs(Math.cos(h)), s = Math.abs(Math.sin(h));
            roomX = Math.min(roomX, Game.FIELD_WALL - (length * c + width * s) / 2);
            roomY = Math.min(roomY, Game.FIELD_WALL - (length * s + width * c) / 2);
        }
        double clear = CLEAR + Math.min(CLEAR_AT_MOST, 2 * estimator.positionUncertainty());
        return new Pose(inside(p.x, roomX - clear), inside(p.y, roomY - clear), heading);
    }

    /** With plain wheels, the robot can't make room beside it. And if it doesn't turn around its middle, that is somewhere else after the turn. */
    private Pose onThePointItTurnsAround(Pose p, double heading) {
        double c = Math.cos(p.heading) - Math.cos(heading), s = Math.sin(p.heading) - Math.sin(heading);
        return new Pose(p.x + model.pivotForward * c - model.pivotLeft * s, p.y + model.pivotForward * s + model.pivotLeft * c, heading);
    }

    /** How the robot drives, as it sees that itself. If it has plain wheels, its middle also swings to the side while it turns: without that. */
    private Twist withoutSwing() {
        Twist v = velocity();
        return model.plain ? new Twist(v.vx - model.pivotLeft * v.omega, 0, v.omega) : v;
    }

    /**
     * How many inches the robot has to drive to a place. One with plain wheels may be there already, and its middle only swings there when
     * it turns.
     */
    private double away(Pose here, Pose place) {
        return (model.plain ? onThePointItTurnsAround(here, place.heading) : here).distanceTo(place);
    }

    private static double inside(double place, double room) {
        return Math.abs(place) > room + OUTSIDE ? place : Math.max(-room, Math.min(room, place));
    }

    /** Stays exactly where it is, pushing back if hit, until another drive command starts. */
    public Command holdPosition() {
        return new Command() {
            @Override
            protected void start() {
                scheduler().takeTurn();
                if (!trusted) return;
                byHand = false;
                staying = true;
                follower.hold(pose(), clock.seconds());
            }

            @Override
            protected void end(boolean interrupted) {
                staying = false;
            }
        }.needs(this).named("hold position").doing();
    }

    /**
     * Takes the robot's exact place and heading from the nearest wall of the field. The robot goes there and pushes gently, until the wall
     * has turned it so that one side lies flat on it. It may have been a few inches off before, for example after a hit, or because its
     * odometry has counted for two minutes. This is for robots without a camera, and for places where the camera sees no tag.
     *
     * <pre>{@code when(() -> gamepad1.b).onPress(robot.drive.squareUp());}</pre>
     *
     * <p>The robot has to stand within two feet of the wall, and it takes one to two seconds. If a ball is in between, the robot looks
     * again beside it. If it finds no wall, it goes on with the place that it knew, and a driver feels the gamepad rumble.
     *
     * <p>One wall only tells how far the robot is from it, and not where along the wall. {@link #squareUpInCorner} tells both. The robot
     * goes by {@code size(...)} in Robot.java, so that has to be right, too.
     *
     * @param sides which sides may touch the wall, if some are not flat: 0 for the front, 180 for the back, 90 for the left and -90 for the
     *     right side. Without them, it takes the side to which it has to turn the least. With plain wheels only the front and the back can
     *     push against a wall
     */
    public Command squareUp(double... sides) {
        return new SquareUp(this, false, sides);
    }

    /** The same with both walls of a corner, one after the other. Then the robot knows its exact place in both directions. */
    public Command squareUpInCorner(double... sides) {
        return new SquareUp(this, true, sides);
    }

    /** Lets go of the wheels. */
    public Command stop() {
        return new Command() {
            @Override
            protected void start() {
                scheduler().takeTurn();
                release();
            }

            @Override
            protected boolean isDone() {
                return true;
            }

            @Override
            protected boolean isStillDone() {
                return false; // whoever keeps a button for this pressed wants the wheels to stay off
            }
        }.needs(this).named("stop").doing();
    }

    /**
     * Drives by hand. Each supplier returns -1 to 1: forward, left and counter-clockwise. In an OpMode
     * use {@code driveWith(gamepad1)}, which calls this for you.
     */
    public StickDrive sticks(DoubleSupplier forward, DoubleSupplier left, DoubleSupplier turn) {
        return new StickDrive(forward, left, turn);
    }

    /**
     * Turns the wheels with numbers of your own, for example to try a controller that you have written yourself. On every loop, as
     * soon as the robot knows where it is, this asks for four powers from -1 to 1: front left, front right, back left, back right. A
     * positive one rolls that corner of the robot forward. The wheels stop when the command ends.
     *
     * <pre>{@code robot.drive.wheelPowers(() -> mine.powersFor(robot.pose(), robot.drive.velocity()))}</pre>
     */
    public Command wheelPowers(Supplier<double[]> powers) {
        Newest<Supplier<double[]>> newest = new Newest<>(powers);
        return new Command() {
            @Override
            protected void start() {
                scheduler().takeTurn();
                release();
                if (trusted) own = () -> newest.get().get();
                else refusedAt = clock.seconds();
            }

            @Override
            protected void end(boolean interrupted) {
                own = null;
            }
        }.needs(this).named("wheel powers").doing(newest);
    }

    /** Limits path speed from now on, in inches per second. */
    public void limitSpeed(double inchesPerSecond) {
        if (Double.isNaN(inchesPerSecond)) isNumber(inchesPerSecond, "The speed in limitSpeed(...)");
        else follower.limitSpeed(inchesPerSecond);
    }

    private void release() {
        byHand = false;
        follower.idle();
    }

    /**
     * Pushes with so many volts more than friction takes. Nothing corrects what the robot does then, so something that it lies against can
     * turn it. Call it on every loop, and {@link #letGo} afterwards.
     *
     * @param way where to, as the robot sees it: 0 is ahead, and a quarter turn is to the left
     * @param toTheLeft the right wheels push with so many volts more, and the left ones with so many less
     */
    void push(double way, double volts, double toTheLeft) {
        if (own != pushing) {
            release();
            odometry.pushesAgainstWall(true);
        }
        own = pushing;
        double c = Math.cos(way), s = Math.sin(way), speed = volts / (model.kVx * Math.abs(c) + model.kVy * Math.abs(s));
        pushForward = speed * c;
        pushLeft = speed * s;
        pushMore = toTheLeft;
    }

    /** Ends {@link #push}. */
    void letGo() {
        if (own != pushing) return;
        own = null;
        odometry.pushesAgainstWall(false);
    }

    private double[] straightOn() {
        double battery = Math.max(8, voltsNow);
        byStick.leaveOut(follower.deadMotor());
        byStick.keepGoing(pushForward, pushLeft, 0, 0, battery, straightOn);
        for (int i = 0; i < 4; i++) straightOn[i] = (straightOn[i] + (i % 2 == 0 ? -pushMore : pushMore)) / battery;
        return straightOn;
    }

    /** Something has held the robot since that time. Without odometry wheels, it may have seemed to move, because its wheels slipped. */
    void heldSince(double then) {
        if (odometry.usesDriveWheels()) estimator.stoodSince(then);
    }

    /** Says that the robot lies flat against a wall, see {@link PoseEstimator#liesAgainstWall}. Returns false if that can't be. */
    boolean liesAgainstWall(boolean alongX, double place, double heading, double farthest) {
        Pose before = pose();
        if (!estimator.liesAgainstWall(alongX, place, heading, farthest)) return false;
        odometry.placed();
        lockedHeading = Double.NaN;
        offAtWall = before.distanceTo(pose());
        turnedAtWall = Math.toDegrees(Math.abs(Angles.wrap(pose().heading - before.heading)));
        wallsTouched++;
        return true;
    }

    double seconds() {
        return clock.seconds();
    }

    /** Where the robot will be once it has worked out a new way, and how it will move then, as it sees that itself. */
    private final class Soon {
        final Pose pose;
        final Twist velocity;
        final Lead lead; // the piece of its old way until then, or null if it isn't on one, or if that turns back before
        private Lead stopping; // with plain wheels: the same until it stops, or null
        private Lead first; // it has to go there before anything else, or null
        private QuickTimes quick;
        private boolean goesOn; // the new way goes on from there

        Soon() {
            Pose here = pose();
            if (takes > 0 && follower.mode() == PathFollower.Mode.PATH) {
                // With plain wheels, it doesn't face the way the path says, so then it goes by how it really drives it.
                Path way = model.plain ? follower.leg() : follower.path();
                double from = model.plain ? follower.distanceAlongLeg() : follower.distanceAlongPath();
                double[] there = model.plain ? follower.comesAlongLeg(takes) : follower.comesTo(takes);
                lead = there[1] > 0 ? Lead.on(way, from, there[0], here, there[1]) : null;
                if (lead != null) {
                    pose = lead.end;
                    velocity = lead.velocity;
                    if (!model.plain) return;
                    quick = new QuickTimes(model, tuning, volts);
                    stopping = Lead.stopping(way, from, there[0] + quick.inchesToStop(there[1]), here);
                    return;
                }
                if (follower.isTurningOnTheSpot()) {
                    double turns = velocity().omega;
                    pose = onThePointItTurnsAround(here, here.heading + turns * takes);
                    velocity = new Twist(0, 0, turns);
                    return;
                }
                // It is about to stop there, or it hardly moves until then.
                PathSample at = new PathSample();
                way.sample(from, at);
                double dx = here.x - at.x, dy = here.y - at.y, turn = Angles.wrap(here.heading - at.heading);
                way.sample(Math.max(from, there[0] - TINY), at);
                pose = new Pose(at.x + dx, at.y + dy, at.heading + turn);
                velocity = new Twist(there[1] * at.tx, there[1] * at.ty, 0).rotate(-pose.heading);
                return;
            }
            lead = null;
            // Without a way, it brakes until then.
            Twist is = withoutSwing(), goes = is.rotate(here.heading);
            double v = is.speed(), brakes = brakes(), t = Math.min(takes, v / brakes);
            double on = v < 1e-6 ? 0 : t * (1 - brakes * t / 2 / v), left = v < 1e-6 ? 1 : 1 - brakes * t / v;
            pose = new Pose(here.x + on * goes.vx, here.y + on * goes.vy, here.heading);
            velocity = new Twist(left * is.vx, left * is.vy, is.omega);
        }

        /** It goes straight ahead or back before anything else, and its new way begins there. */
        Soon(Lead first) {
            this.first = first;
            pose = first.end;
            velocity = Twist.ZERO;
            lead = null;
        }

        /** How hard the robot can brake, in in/s^2. */
        private double brakes() {
            return tuning.grip * Math.min(model.maxBrakeX, model.maxBrakeY);
        }

        /**
         * The best way to a place from there, or null. A robot with plain wheels may be too fast to turn off. Then it stops on its old way
         * first. That one may bend, so straight on there may be no room for that.
         */
        Path to(Pose place, WayFinder finder, double battery) {
            Path its = finder.find(pose, velocity, place, model, tuning, battery);
            if (first != null) return its == null ? null : first.stopThen(its);
            if (stopping == null || its != null && !quick.isTooFast(its.legs().get(0), velocity.speed())) return goesOnTo(its) ? lead.then(its) : its;
            Path after = finder.find(stopping.end, Twist.ZERO, place, model, tuning, battery);
            return after == null ? its : stopping.stopThen(after);
        }

        /** Whether a new way goes on from there. If not, it begins where the robot can turn back, and the robot goes there from where it is. */
        boolean goesOnTo(Path way) {
            goesOn = way != null && lead != null && lead.goesOnTo(way, FACES);
            return goesOn;
        }

        /** Whether the robot is too far beside its new way by now, because it took longer than that, or because something has held the robot up. */
        boolean hasMissed(Path way) {
            double on = 0, before;
            Pose here = pose();
            if (model.plain && away(here, way.start()) < MISSED) return false; // it turns on the spot first
            PathSample at = new PathSample();
            way.sample(0, at);
            Twist goes = withoutSwing().rotate(here.heading);
            double v = goes.speed();
            if (!goesOn && goes.vx * at.tx + goes.vy * at.ty < v * Math.cos(TURNS_OFF)) {
                double stops = v / (2 * brakes()); // it rolls on for as long as if it went on like this for so many seconds
                return Math.hypot(at.x - here.x - stops * goes.vx, at.y - here.y - stops * goes.vy) > PAST;
            }
            do {
                before = on;
                on = way.closest(here.x, here.y, on, at);
            } while (on - before > 1);
            return Math.hypot(at.x - here.x, at.y - here.y) > MISSED;
        }
    }

    /** Works out a way. Meanwhile somebody else runs the robot's loops. */
    private <T> T thinks(Supplier<T> way) {
        double began = clock.seconds();
        T found = scheduler.workOut(way);
        double took = Math.min(TAKES_AT_MOST, clock.seconds() - began);
        takes = Math.max(took, takes + QUICKER * (took - takes));
        return found;
    }

    /** A robot that is slower than so many inches per second stops by itself. */
    private static final double MOVES = 3;

    /**
     * Works out a way, and how fast the robot can go on it. That takes a hub a few loops, and many of them the first time after the robot has been
     * switched on. A robot that is on its way goes on meanwhile. One that a driver has moved until now brakes.
     */
    private Path worksOut(Supplier<Path> way) {
        double battery = volts;
        brakes = follower.mode() == PathFollower.Mode.IDLE && Math.hypot(velocity().vx, velocity().vy) > MOVES;
        Path found = thinks(() -> {
            Path its = way.get();
            if (its != null) follower.getReady(its, battery);
            return its;
        });
        brakes = false;
        return found;
    }

    /** With plain wheels: where the robot is once it faces that way, if it turns as soon as it has room for that. */
    Pose onceItFaces(double heading) {
        double first = makesRoom(at -> heading, 0);
        return onThePointItTurnsAround(ahead(pose(), Double.isNaN(first) ? 0 : first), heading);
    }

    /** So many inches straight ahead of there, or behind. */
    private static Pose ahead(Pose from, double inches) {
        return new Pose(from.x + inches * Math.cos(from.heading), from.y + inches * Math.sin(from.heading), from.heading);
    }

    /** So many inches beside where it should be don't matter. And a piece that is shorter than so many is none. */
    private static final double HARDLY_BESIDE = 0.3, SHORTEST = 1;

    /**
     * Sets out for a place around everything that stands there, if the robot has plain wheels. This is for commands that put it somewhere before they
     * do something. Returns false if there is no way.
     */
    boolean setsOutFor(Pose place) {
        double first = withoutSwing().speed() > MOVES ? Double.NaN : makesRoom(at -> place.heading, 0);
        if (!Double.isNaN(first)) {
            // Most of the time, it only has to turn and go straight there, after it has made room for that.
            Pose here = pose(), from = onThePointItTurnsAround(ahead(here, first), place.heading);
            double dx = place.x - from.x, dy = place.y - from.y, c = Math.cos(place.heading), s = Math.sin(place.heading), on = dx * c + dy * s;
            boolean free = Math.abs(dy * c - dx * s) < HARDLY_BESIDE;
            for (double k = 1; k < Math.abs(on) && free; k++) free = isAwayFromAll(ahead(from, Math.copySign(k, on)), 0);
            if (free) {
                Lead makesRoom = first == 0 ? null : Lead.straight(here, first), goes = Math.abs(on) < SHORTEST ? null : Lead.straight(from, on);
                if (makesRoom == null && goes == null) follower.hold(place, clock.seconds());
                else follower.follow(makesRoom == null ? goes.turnBefore(here) : goes == null ? makesRoom.stopThenTurn(from)
                        : makesRoom.stopThen(goes.stops()), clock.seconds(), volts);
                return true;
            }
        }
        WayFinder finder = wayFinder();
        Soon soon = new Soon();
        double battery = volts;
        Path way = worksOut(() -> soon.to(place, finder, battery));
        if (way != null) follower.follow(way, clock.seconds(), volts);
        return way != null;
    }

    private abstract class DriveCommand extends Command {
        private boolean refused;

        DriveCommand() {
            needs(Drive.this);
        }

        boolean canGo() {
            refused = !canFindPlaces();
            return !refused;
        }

        /** It went there once, and that is all that somebody wants who still asks for it. By now a driver may have the sticks. */
        @Override
        protected boolean isStillDone() {
            return !refused || !canFindPlaces();
        }

        @Override
        protected boolean isDone() {
            return follower.isDone();
        }

        @Override
        protected void end(boolean interrupted) {
            if (!interrupted) return;
            scheduler().takeTurn();
            release();
        }

        /** A robot that could go somewhere may also lose its place on the way. */
        @Override
        protected String failure() {
            boolean lost = hasRefused() && (!trusted || isLost());
            return refused || lost ? "refused" : follower.gaveUp() ? "gave up" : null;
        }
    }

    /** Goes to a place that is worked out when it starts. */
    private abstract class GoCommand extends DriveCommand {
        private final Supplier<Pose> target;
        private boolean nowhere;
        boolean noWay;

        GoCommand(Supplier<Pose> target) {
            this.target = target;
        }

        /** Sets out for that place. Returns false if there is no way to it. */
        abstract boolean goes(Pose there);

        /** Where to go, or null. */
        private Pose place() {
            Pose there = target.get();
            return there != null && isPlace(there, PLACE) ? there : null;
        }

        @Override
        protected void start() {
            nowhere = noWay = false;
            if (!canGo()) return;
            Pose there = place();
            scheduler().takeTurn();
            nowhere = there == null;
            noWay = !nowhere && !goes(there);
            if (nowhere || noWay) refuses();
            else byHand = false;
        }

        /** If there was nowhere to go, there may be somewhere by now. */
        @Override
        protected boolean isStillDone() {
            return nowhere ? place() == null : super.isStillDone();
        }

        @Override
        protected String failure() {
            return nowhere ? "nowhere to go" : noWay ? "no way" : super.failure();
        }
    }

    /** Whether the robot can turn so far on the spot without touching anything. If nobody has said how large it is, nobody knows, so it may. */
    private boolean hasRoomToTurn(double turn) {
        if (length == 0 || estimator.isGuess()) return true;
        Passing its;
        synchronized (lock) {
            wayFinder(); // the team may just have named other things
            its = passing;
        }
        if (!its.canTurn(pose(), turn, model.pivotForward, model.pivotLeft)) return false;
        return !model.plain || newLookout(length, width).canTurn(pose(), turn, traffic.others(), clock.seconds());
    }

    /** Somebody who looks out for other robots, for a robot of this size. */
    private Lookout newLookout(double sizeX, double sizeY) {
        Lookout its = new Lookout(sizeX, sizeY, traffic.floor());
        return model.plain ? its.onPlainWheels(model.pivotForward) : its;
    }

    /** Whether the robot can turn so far on the spot without touching anything, if that is so for a {@link Lookout#EACH_HEADING} less. */
    private boolean hasRoomToTurn(double turn, Lookout lookout) {
        Pose here = pose(), there = turned(here.heading + turn);
        // Next to a wall it goes to another place while it turns, but it may have turned already before it gets there.
        double room = roomForTurning();
        for (int i = 0; i < CORNERS; i++) {
            double heading = here.heading + turn - Math.copySign(i * Lookout.EACH_HEADING / CORNERS, turn);
            Pose its = model.plain ? onThePointItTurnsAround(here, heading) : new Pose(here.x, here.y, heading);
            if (!isAwayFromAll(its, room) || model.plain && !isAwayFromWalls(its, room)) return false;
        }
        return isAwayFromAll(there, room) && lookout.isFree(there, traffic.others());
    }

    /** Whether the robot would be so many inches away from the walls of the field there. */
    private boolean isAwayFromWalls(Pose there, double inches) {
        double sizeX = length > 0 ? length : LARGEST, sizeY = width > 0 ? width : LARGEST;
        double c = Math.abs(Math.cos(there.heading)), s = Math.abs(Math.sin(there.heading));
        double x = Math.abs(there.x) + (sizeX * c + sizeY * s) / 2, y = Math.abs(there.y) + (sizeX * s + sizeY * c) / 2;
        return Math.max(x, y) < Game.FIELD_WALL - inches;
    }

    /**
     * To get room for turning, the robot goes up to so many inches away. It tries so many directions, and looks for so many inches more room
     * there.
     */
    private static final int GOES_AWAY = 24, DIRECTIONS = 16;
    private static final double SURELY = 0.7;

    /** When it lets go of a robot that it has pushed, it goes straight back, or in a direction so many degrees beside that if there is no room. */
    private static final int[] BEHIND = {0, 20, -20, 40, -40, 60, -60};

    /**
     * The closest place where the robot can turn all the way around, or null if it can't get to one. With plain wheels, that is straight
     * ahead or behind.
     *
     * @param more so many inches further away from other robots than it needs for that
     */
    private Pose roomToTurn(Pose here, double more) {
        return roomToTurn(here, more, true);
    }

    /**
     * The same for a robot that may not be able to go there straight away.
     *
     * @param straight false if it is going to find a way to there, so that place may be in any direction, and behind something
     */
    private Pose roomToTurn(Pose here, double more, boolean straight) {
        double around = cornersAreAway() + roomForTurning(), c0 = Math.cos(here.heading), s0 = Math.sin(here.heading);
        double x = model.plain ? here.x + model.pivotForward * c0 - model.pivotLeft * s0 : here.x;
        double y = model.plain ? here.y + model.pivotForward * s0 + model.pivotLeft * c0 : here.y;
        if (canTurn(x, y, around, more)) return here;
        for (int inches = 2; inches <= GOES_AWAY; inches += 2) {
            for (int i = 0; i < DIRECTIONS; i += model.plain && straight ? DIRECTIONS / 2 : 1) {
                double way = here.heading + 2 * Math.PI * i / DIRECTIONS, c = Math.cos(way), s = Math.sin(way);
                if (!canTurn(x + inches * c, y + inches * s, around + SURELY, more)) continue;
                boolean free = true;
                for (int k = 2; k < inches && free && straight; k += 2) {
                    free = isAwayFromAll(new Pose(here.x + k * c, here.y + k * s, here.heading), 0);
                }
                if (free) return new Pose(here.x + inches * c, here.y + inches * s, here.heading);
            }
        }
        return null;
    }

    private boolean canTurn(double x, double y, double around, double more) {
        if (Math.max(Math.abs(x), Math.abs(y)) > Game.FIELD_WALL - around) return false;
        for (Obstacle o : obstacles) if (o.distanceTo(x, y) < around) return false;
        for (Obstacle o : avoided) if (o.distanceTo(x, y) < around) return false;
        for (Traffic.Other o : traffic.others()) if (Math.hypot(o.x - x, o.y - y) < around + o.radius() + more) return false;
        return true;
    }

    /** Inches from the point that the robot turns around to the corner that is furthest away. */
    double cornersAreAway() {
        double sizeX = length > 0 ? length : LARGEST, sizeY = width > 0 ? width : LARGEST;
        if (!model.plain) return Math.hypot(sizeX, sizeY) / 2;
        return Math.hypot(sizeX / 2 + Math.abs(model.pivotForward), sizeY / 2 + Math.abs(model.pivotLeft));
    }

    /** Whether the robot would be so many inches away from everything there that stands on the field. */
    private boolean isAwayFromAll(Pose there, double inches) {
        double sizeX = length > 0 ? length : LARGEST, sizeY = width > 0 ? width : LARGEST;
        for (Obstacle o : obstacles) if (o.touches(there, sizeX, sizeY, inches)) return false;
        for (Obstacle o : avoided) if (o.touches(there, sizeX, sizeY, inches)) return false;
        return true;
    }

    /** What {@link #findWayTo} deals with other robots like. */
    private enum Style { USUAL, SAFE, AGGRESSIVE }

    /** Goes there on a way that it finds itself, see {@link Drive#findWayTo(double, double, double)}. */
    public final class FindWay extends GoCommand {
        /** When it is so many inches away from its way, or from its goal, it finds a new way, but only after so many seconds. */
        private static final double LOST = 6, AGAIN = 0.3;

        /** The same for one with plain wheels that has been pushed away from its place, because it has to turn before it can go back. */
        private static final double OFF = 4;

        /**
         * If it is suddenly so many inches further away from its goal while it turns there, or so many seconds later, it has run into something. The
         * same if it is suddenly so many inches beside its path, and has slid to the side by more than so many.
         */
        private static final double PUSHED = 2.5, JUST = 0.3, PUSHED_ASIDE = 2, SLID = 1.2;

        /**
         * What stands in its way without being on the map may be another robot. It is taken to be round, and so many inches thick. If two of
         * them seem to be closer together than the second number, they are the same one.
         */
        private static final double THICK = 18, SAME = 14;

        /** After so many of them, it gives up. */
        private static final int MOST = 5;

        /**
         * If the team names something that is so close to its way, in inches, it looks for another one. If it can't get past at all, it stops so many
         * inches before that, and waits so many seconds.
         */
        private static final double CLOSE = 0.5, BEFORE = 2, PATIENCE = 3;

        private static final String NAMED = "named";

        /** At the end of its name. The page of a run looks for the first one. */
        private static final String SAFE = ", safe", AGGRESSIVE = ", aggressive";

        /** When it is on its way to one place already, it only changes over to another one that takes so many seconds less. */
        private static final double STAYS = 0.3;

        /** A place closer than so many inches is where it is. And at full speed it needs less than so many to become slow. */
        private static final double NEXT = 1.5, BRAKES = 25;

        /** To know how long the rest of its way takes, it asks for the time at so many places on it. */
        private static final int POINTS = 16;

        /** Another robot that moves out of the way by itself gets so many seconds for that. */
        private static final double YIELDS = 0.4;

        /**
         * Most robots that stand in the way are gone soon. So a way around one may only take so many seconds longer than the way that it blocks, and
         * so many more as it has been standing there, because the longer that was, the longer it will probably stay.
         */
        private static final double LONGER = 1;

        /**
         * When it is slower than so many in/s, it can turn on the spot to look around. Then it looks for so many seconds, and so many more for
         * each radian that it has to turn. When it is that close to where it wants to face, in radians, it sees what it can see from there.
         */
        private static final double SLOW_ENOUGH = 15, LOOKS_FOR = 0.7, LOOKS_LONGER = 0.4, LOOKS_THERE = 0.06;

        /**
         * It stops turning with this share of its strength. And when it has less than so many radians to turn, its corners don't swing far
         * any more.
         */
        private static final double STOPS_TURNING = 0.6, TURNS_ON = 0.15;

        /** Every way has room for its turns. So it only asks for that again if something has pushed it away from there by so many inches. */
        private static final double BESIDE_CORNER = 1;

        /** While it turns on the spot in the first inches of a part of its way, it may slide to the side by itself. */
        private static final double BEGINS = 1;

        /** When it has waited for so many seconds where it has no room to turn, it goes back to where it can look around. */
        private static final double GOES_BACK = 1;

        /**
         * No robot may hold another one in its place for 3 seconds. It does until one of them is 24 inches away from there (in BIOBUZZ, rule G421).
         * So when it has pushed for so many seconds, it goes around. If it is held up again before it is so many inches away, it only pushes for
         * so many seconds. Then it goes back, for so many seconds at most, because somebody may also stand there.
         */
        private static final double LETS_GO = 1.8, FURTHER = 24, ONCE_MORE = 0.4, GOES_FOR = 1.5;

        /**
         * One with plain wheels may get stuck where it can't turn, so that no way begins there. Then it first goes back along its old way for so many
         * inches, or for up to so many times as many, because nothing stands there.
         */
        private static final double BACK = 6;
        private static final int TRIES = 4;

        /**
         * When it gets nowhere so close to something that stands on the field, it is that which is in the way, and not a robot. If one with
         * plain wheels is pushed aside, and that is closer beside it than the second number, in inches, it has touched that.
         */
        private static final double AT_IT = 6, BESIDE_IT = 3;

        private final double sizeX = length > 0 ? length : LARGEST, sizeY = width > 0 ? width : LARGEST;
        private final List<Pose> also = new ArrayList<>(); // it may go to one of these instead
        private final List<Double> sooner = new ArrayList<>(); // if it is there so many seconds sooner
        private Pose first; // the place that it was asked for
        private Pose goal; // where it goes
        private double straight; // it was so many inches away from that when it began to go straight there, or 0 if it is on a way
        private Pose chosen; // while it works out a way: where that leads to, or null if there is none
        private boolean isOnItsWay;
        private double lookedAt, stoodAt;
        private boolean waits;
        private List<Obstacle> named; // what the team wanted it to avoid when it looked for its way
        private Style style = Style.USUAL;
        private String is = "find way"; // what the log and the dashboard call it, without its style
        private Object[] there = {};
        private Lookout lookout; // or null if it doesn't look out for other robots
        private double heldUpSince, straightOn; // so many seconds it would take if nobody was in the way
        private boolean tooLong; // there is a way past somebody, but that takes longer than to wait
        private Path ahead; // it has turned to look where this path goes on, or null
        private double aheadFrom, looksTo, looksUntil, looksAgain; // from so many inches on, facing there, until then, and not again before that
        private double checksAgain; // while somebody is in the way, it looks at somebody else then
        private Pose pushedAt; // where it began to push somebody, or null
        private double pushedTo; // and in which direction
        private double pushed, ranAt; // for so many seconds, and when it asked last
        private boolean letGo;
        private double backUntil;
        private double swings, swingsAt, closest; // at its goal: which way it turns, when it did so last, and how close to the goal it has been
        private double beside, besideAt; // how far beside its path it has been until now, and when it was there last, or NaN on a new path
        private final Jolt jolt = new Jolt();
        private double slid; // how many inches to its left it has slid just now
        private Path onLeg; // and on which part of its path that was

        FindWay(Supplier<Pose> target) {
            super(target);
        }

        private FindWay there(Object... numbers) {
            there = numbers;
            List<Object> all = new ArrayList<>(Arrays.asList(there));
            all.add(style);
            for (Pose p : also) Collections.addAll(all, p.x, p.y, p.heading);
            all.addAll(sooner);
            if (there.length > 0) doing(all.toArray());
            named(is + (also.isEmpty() ? "" : " or another place") + (style == Style.SAFE ? SAFE : style == Style.AGGRESSIVE ? AGGRESSIVE : ""));
            return this;
        }

        /**
         * It goes to this place instead if it gets there sooner. If another robot is in its way to one place, it may change over to another one.
         *
         * <pre>{@code robot.drive.findWayTo(44, -12.75, 180).orTo(Pose.of(-44, -12.75, 0))}</pre>
         */
        public FindWay orTo(Pose place) {
            return orTo(place, 0);
        }

        /** The same, but only if it gets there so many seconds sooner, because that place is not as good. */
        public FindWay orTo(Pose place, double seconds) {
            if (!isPlace(place, PLACE) || !isNumber(seconds, "orTo(..., seconds)")) return this;
            canGoTo(place);
            also.add(place);
            sooner.add(seconds);
            return there(there);
        }

        /** The place to which it goes, or has gone. Null as long as it hasn't found a way. */
        public Pose goal() {
            return isOnItsWay ? goal : null;
        }

        /**
         * Looks out for other robots. When one is in the way, this robot goes around it, or stops in front of it and waits until it is gone.
         * {@link Drive#isWaiting} is true meanwhile. If the other one stays, this never ends by itself, so an autonomous needs
         * {@code .timeout(seconds)}.
         *
         * <p>That takes a camera that sees the floor, see {@code docs/cameras.md}. Before the robot goes where no camera has looked for a few
         * seconds, it turns to look there. It passes slowly what it can't see from where it stands. Without a camera, it goes at half speed
         * everywhere, and it only notices another robot once it runs into it.
         */
        public FindWay safe() {
            style = Style.SAFE;
            return there(there);
        }

        /**
         * Goes at full speed, whoever is in the way, and pushes other robots aside. When it can't get past one, it lets go after 2 seconds and
         * goes around, because a robot must not hold another one for longer than 3.
         *
         * <p>This is for driver control. During autonomous, it may meet a robot of the other alliance on its own side, and that is a foul.
         */
        public FindWay aggressive() {
            style = Style.AGGRESSIVE;
            return there(there);
        }

        @Override
        boolean goes(Pose there) {
            goal = first = there;
            isOnItsWay = false;
            waits = false;
            met = Collections.emptyList();
            heldUpSince = looksAt = Double.NaN;
            ahead = null;
            looksAgain = checksAgain = 0;
            pushedAt = null;
            letGo = false;
            backUntil = Double.POSITIVE_INFINITY;
            ranAt = clock.seconds();
            lookout = style == Style.SAFE ? newLookout(sizeX, sizeY) : null;
            return canGoTo(there) && (finds(null) || foundNone());
        }

        private boolean foundNone() {
            if (misled == null) misled = "findWayTo(...) found no way from " + pose() + " to " + goal + ".";
            return false;
        }

        /** Finds a way from where the robot is now, and sets out on it. If it was on another one, that is because of something. */
        private boolean finds(String because) {
            named = avoided;
            WayFinder known = met.isEmpty() ? wayFinder() : wayFinder().besides(met);
            if (lookout == null) return finds(known, because);
            lookout.ask();
            Pose here = pose();
            double battery = volts;
            WayFinder alone = known.with(lookout);
            boolean[] taken = taken();
            DoubleSupplier most = () -> {
                int its = soonest(alone, here, battery, taken);
                return its < 0 ? Double.MAX_VALUE : seconds(alone, here, its, battery) + LONGER;
            };
            // If the way past the others is much longer, it goes straight on at first. It takes that way once it is held up for long enough.
            return findsPast(alone, because, most) || finds(alone, because);
        }

        /** Finds a way past the other robots, or returns false if there are none, or if it takes more than so many seconds. */
        private boolean findsPast(WayFinder known, String because, DoubleSupplier most) {
            List<Obstacle> others = lookout.around(traffic.others(), pose().x, pose().y, withoutSwing().speed(), clock.seconds(), 0);
            return !others.isEmpty() && finds(known.besides(others), because, most);
        }

        private boolean finds(WayFinder finder, String because) {
            return finds(finder, because, () -> Double.MAX_VALUE);
        }

        private boolean finds(WayFinder finder, String because, DoubleSupplier most) {
            Lead back = model.plain && withoutSwing().speed() < MOVES ? backsOff() : null;
            Soon soon = back == null ? new Soon() : new Soon(back);
            Path way = finds(finder, most, soon);
            // Where it has backed off as far as it can, it may have no room to turn. From where it touches the other robot, it may turn sooner.
            if (way == null && back != null && !tooLong || way != null && soon.hasMissed(way)) {
                back = null;
                way = finds(finder, most, soon = new Soon());
            }
            boolean next = way == null && back == null && chosen != null && !isCareful(soon.pose, chosen) && finder.isNextTo(soon.pose, chosen);
            boolean taken = chosen != null && finder.whatIsAt(chosen) != null;
            if (way == null && !next && !taken && !tooLong && model.plain && follower.mode() == PathFollower.Mode.PATH) {
                Path leg = follower.leg();
                double from = follower.distanceAlongLeg();
                for (int i = 1; i <= TRIES && way == null; i++) {
                    back = Lead.back(leg, from, i * BACK);
                    if (back == null) break;
                    way = finds(finder, most, soon = new Soon(back));
                }
            }
            Pose here = soon.pose;
            lookedAt = clock.seconds();
            if (tooLong || chosen == null) return false;
            if (way != null) follower.follow(way, lookedAt, volts);
            else if (next) follower.hold(chosen, lookedAt);
            else return false;
            straight = way != null ? 0 : away(here, chosen);
            closest = Double.MAX_VALUE;
            besideAt = Double.NaN;
            goal = chosen;
            isOnItsWay = true;
            if (style == Style.AGGRESSIVE) follower.pushesFor(2 * LETS_GO); // it lets go before that, see pushesTooLong
            if (because != null) {
                newWays++;
                whyNewWay = because;
            }
            return true;
        }

        /** Right next to a place it goes straight there, unless somebody stands so close that it has to be careful. */
        private boolean isCareful(Pose here, Pose place) {
            if (lookout == null) return false;
            if (away(here, place) > NEXT) return !lookout.isFree(place, traffic.others());
            return model.plain && !lookout.canTurn(here, Angles.wrap(place.heading - here.heading), traffic.others(), clock.seconds());
        }

        /** The place that it was asked for, or one of the others. */
        private Pose place(int i) {
            return i == 0 ? first : also.get(i - 1);
        }

        /** Whether another robot stands at each of its places. */
        private boolean[] taken() {
            boolean[] all = new boolean[also.size() + 1];
            if (model.plain && also.size() > 0) {
                // It turns when it is there, and nobody sees then where the others are. So it likes a place with more room.
                for (int i = 0; i < all.length; i++) {
                    all[i] = lookout != null && !lookout.isRoomyGoal(place(i), traffic.others());
                    for (Obstacle o : met) all[i] |= o.touches(place(i), sizeX, sizeY, 1);
                }
                if (!areAll(all)) return all;
            }
            for (int i = 0; i < all.length; i++) all[i] = lookout != null && !lookout.isFreeGoal(place(i), traffic.others());
            return all;
        }

        private boolean areAll(boolean[] taken) {
            boolean all = true;
            for (boolean each : taken) all &= each;
            return all;
        }

        /** Seconds until it would be at one of its places, and more than that if the place isn't as good. */
        private double seconds(WayFinder finder, Pose here, int place, double battery) {
            return finder.seconds(here, place(place), model, tuning, battery) + (place == 0 ? 0 : sooner.get(place - 1));
        }

        /** Which of its places it reaches soonest, or -1 if there is no way to any of them. Taken ones only count if all of them are. */
        private int soonest(WayFinder finder, Pose here, double battery, boolean[] taken) {
            int best = -1;
            double least = Double.POSITIVE_INFINITY;
            boolean any = areAll(taken);
            for (int i = 0; i < taken.length; i++) {
                double its = taken[i] && !any ? least : seconds(finder, here, i, battery) - (isOnItsWay && place(i) == goal ? STAYS : 0);
                if (its >= least) continue;
                least = its;
                best = i;
            }
            return best;
        }

        private Path finds(WayFinder finder, DoubleSupplier most, Soon soon) {
            boolean[] taken = taken(), careful = new boolean[taken.length];
            for (int i = 0; i < careful.length; i++) careful[i] = isCareful(soon.pose, place(i));
            double battery = volts;
            tooLong = false;
            return worksOut(() -> {
                int to = also.isEmpty() ? 0 : soonest(finder, soon.pose, battery, taken);
                chosen = to < 0 ? null : place(to);
                if (to < 0 || soon.first == null && !careful[to] && finder.isNextTo(soon.pose, chosen)) return null;
                Path its = soon.to(chosen, finder, battery);
                tooLong = its != null && seconds(its, battery) > most.getAsDouble();
                return tooLong ? null : its;
            });
        }

        private double seconds(Path way, double battery) {
            double[][] all = PathFollower.forecast(way, model, tuning, battery);
            return all[all.length - 1][all[all.length - 1].length - 1];
        }

        /** A way around somebody may take so many seconds now. */
        private DoubleSupplier mostAround(double now) {
            double most = straightOn + LONGER + Math.max(now - heldUpSince, lookout.standsFor(now));
            return () -> most;
        }

        @Override
        protected void run() {
            scheduler().takeTurn();
            double now = clock.seconds();
            boolean foul = style == Style.AGGRESSIVE && pushesTooLong(now);
            if (!follower.isDone()) stoodAt = now;
            if (ahead != null) looksAhead(now);
            if (looksAt > 0) looksAtIt(now);
            if (ahead == null && !(looksAt > 0) && lookout != null && !waits && follower.mode() == PathFollower.Mode.PATH) looksOut(now);
            boolean turnsAtGoal = model.plain && follower.mode() == PathFollower.Mode.HOLD;
            if (turnsAtGoal && !(looksAt > 0) && lookout != null && !waits && !follower.isDone()) looksWhileItTurns(now);
            if (follower.mode() == PathFollower.Mode.PATH) passesSlowly();
            if (model.plain) jolt.reads(now, pose(), velocity(), model.pivotForward, ahead());
            boolean isPushed = model.plain && follower.mode() == PathFollower.Mode.HOLD && isPushedAway(now);
            double aside = model.plain && follower.mode() == PathFollower.Mode.PATH ? isPushedAside(now) : 0;
            if (ahead != null || looksAt > 0 || now - lookedAt < AGAIN || backUntil < Double.POSITIVE_INFINITY) return;
            if (waits) {
                if (finds(NAMED)) {
                    waits = false;
                } else if (now - stoodAt > PATIENCE) {
                    waits = false;
                    noWay = true;
                    foundNone();
                    refuses();
                }
            } else if (follower.mode() == PathFollower.Mode.PATH) {
                if (foul) letsGo();
                else if (follower.getsNowhere() && (style != Style.AGGRESSIVE || isAtSomething())) goesAround();
                else if (aside != 0 && (jolt.isShove() || isBesideWhatItKnows(-aside))) finds("shoved");
                else if (aside != 0 && met.size() < MOST) turnsAside(aside);
                else if (hasNoRoomAtCorner()) finds("no room to turn");
                else if (Math.abs(follower.positionError()) > LOST) finds("far off");
                else if (named != avoided) staysAway();
            } else if (isPushed && jolt.isHard()) {
                finds("shoved");
            } else if (model.plain && follower.mode() == PathFollower.Mode.HOLD && (isPushed || follower.getsNowhere())) {
                turnsElsewhere(isPushed);
            } else if ((lookout != null || model.plain) && follower.mode() == PathFollower.Mode.HOLD
                    && away(pose(), goal) > Math.max(model.plain ? OFF : LOST, straight + NEXT)) {
                finds("pushed away");
            }
        }

        @Override
        protected boolean isDone() {
            return !waits && ahead == null && !(looksAt > 0) && (super.isDone() || clock.seconds() > backUntil);
        }

        @Override
        protected void end(boolean interrupted) {
            super.end(interrupted);
            if (failure() != null) for (Obstacle o : met) traffic.bumped(o.x, o.y); // whoever drives next should know what stopped this one
            met = Collections.emptyList();
            looksAt = Double.NaN;
        }

        /** Something has pushed it away from where it stops to turn on the spot, and where it is now, it has no room for that. */
        private boolean hasNoRoomAtCorner() {
            if (!model.plain || !follower.isAtCorner()) return false;
            double turn = Angles.wrap(follower.target().heading - pose().heading);
            return Math.abs(turn) > TURNS_ON && away(pose(), follower.target()) > BESIDE_CORNER && !Drive.this.hasRoomToTurn(turn);
        }

        /** Something stands in its way that is not on the map. So it looks for a way around that. If there is none, that may go away. */
        private boolean goesAround() {
            if (met.size() == MOST) return false;
            Vec2 it = inFront(0);
            meets(model.plain ? felt(new Bump(sizeX, sizeY, THICK / 2, SAME).inFront(pose(), ahead(), known())) : inFront(THICK / 2));
            return finds(it.toString());
        }

        /** Where somebody stands whom the robot has hit, or that place if it has not felt a hit. */
        private Vec2 felt(Vec2 otherwise) {
            return jolt.remembers() ? new Bump(sizeX, sizeY, THICK / 2, SAME).felt(pose(), ahead(), jolt, known()) : otherwise;
        }

        /** Where others stand, as far as it knows: it has run into them before, or a camera has seen them. */
        private List<Vec2> known() {
            List<Vec2> all = new ArrayList<>();
            for (Obstacle o : met) all.add(new Vec2(o.x, o.y));
            for (Obstacle o : traffic.soon(0)) all.add(new Vec2(o.x, o.y));
            return all;
        }

        /** Remembers that somebody stands there, so that the next ways go around them. */
        private void meets(Vec2 middle) {
            List<Obstacle> all = new ArrayList<>();
            // Two robots are never that close together, so it is the same one, and now it is clearer where that stands.
            for (Obstacle o : met) if (!model.plain || Math.hypot(o.x - middle.x, o.y - middle.y) > SAME) all.add(o);
            all.add(Obstacle.circle("something in the way", middle.x, middle.y, THICK / 2));
            met = all;
            if (model.plain) traffic.bumped(middle.x, middle.y); // it can't squeeze past that, so it may like another place better
        }

        /**
         * A robot with plain wheels turns when it is at its goal, and one of its corners has run into something. So it looks for a way on
         * which it turns somewhere else.
         */
        private void turnsElsewhere(boolean isPushed) {
            double turn = Angles.wrap(follower.turnsTo() - pose().heading);
            if (!isPushed && Double.isNaN(turn)) goesAround();
            if (!isPushed && !(Math.abs(turn) > TURNS_ON) || met.size() == MOST) return;
            double front = sizeX / 2 - model.pivotForward, rear = sizeX / 2 + model.pivotForward, side = isPushed ? swings : Math.signum(turn);
            // The end that is further away from the axle swings out more, and with that it goes to this side, or to the other one.
            double way = front > rear ? 1 : -1;
            Vec2 middle = new Bump(sizeX, sizeY, THICK / 2, SAME).turningInto(pose(), way, way * side, known());
            meets(middle);
            finds(middle.toString());
        }

        /**
         * Something has just pushed a robot with plain wheels off its path, because it never goes to the side by itself: 1 to its left, and -1 to its
         * right. Or 0 if nothing has.
         */
        private double isPushedAside(double now) {
            double off = follower.positionError() * ahead();
            boolean begins = follower.isTurningOnTheSpot() && follower.distanceAlongLeg() < BEGINS;
            boolean isNew = Double.isNaN(besideAt) || follower.leg() != onLeg || begins;
            double dt = isNew ? JUST : Math.min(JUST, now - besideAt);
            Twist v = velocity();
            slid = slid * (1 - dt / JUST) + (isNew ? 0 : (v.vy + model.pivotForward * v.omega) * dt);
            beside += (off - beside) * dt / JUST;
            besideAt = now;
            onLeg = follower.leg();
            return Math.abs(slid) > SLID && (off - beside) * Math.signum(slid) > PUSHED_ASIDE ? Math.signum(slid) : 0;
        }

        /** Whether a robot with plain wheels has to drive ahead to get on, 1, or backward, -1. */
        private double ahead() {
            return Math.cos(follower.wayOn() - pose().heading) > 0 ? 1 : -1;
        }

        /** One of its corners in front has run into what pushes it to that side. So it remembers where that stands, and looks for a way past it. */
        private void turnsAside(double side) {
            Vec2 middle = felt(new Bump(sizeX, sizeY, THICK / 2, SAME).atCorner(pose(), ahead(), -side, known()));
            meets(middle);
            finds("pushed aside by " + middle);
        }

        /** Whether something has pushed the robot away from its goal while it turned there. Then one of its corners has run into that. */
        private boolean isPushedAway(double now) {
            double turn = Angles.wrap(follower.turnsTo() - pose().heading), off = away(pose(), goal);
            closest = Math.min(closest, off);
            if (Math.abs(turn) > TURNS_ON && off < closest + PUSHED / 2) {
                swings = Math.signum(turn);
                swingsAt = now;
            }
            return off > closest + PUSHED && now - swingsAt < JUST;
        }

        /**
         * A robot with plain wheels can't turn away from what it touches, because its corners are in the way. So it goes straight away from
         * there first, until they get past that. Null if it touches nobody, or if there is no room behind it.
         */
        private Lead backsOff() {
            Traffic.Other it = traffic.touches(pose(), sizeX, sizeY);
            if (it == null) return null;
            double turns = velocity().omega;
            Pose here = turned(pose().heading + turns * Math.abs(turns) / (2 * STOPS_TURNING * model.maxAccelW));
            int way = (it.x - here.x) * Math.cos(here.heading) + (it.y - here.y) * Math.sin(here.heading) > 0 ? -1 : 1;
            double end = sizeX / 2 + way * model.pivotForward, inches = Math.hypot(end, sizeY / 2) - end + Lookout.ROOM;
            for (; inches > 1; inches--) {
                Lead back = Lead.straight(here, way * inches);
                if (isAwayFromAll(back.end, 0) && isAwayFromWalls(back.end, 0)) return back;
            }
            return null;
        }

        /** The place so many inches in front of the robot, the way it has to go on. */
        private Vec2 inFront(double inches) {
            Pose here = pose();
            double way = follower.wayOn();
            if (model.plain) way = Math.cos(way - here.heading) > 0 ? here.heading : here.heading + Math.PI; // it only pushes ahead and back
            double c = Math.abs(Math.cos(way - here.heading)), s = Math.abs(Math.sin(way - here.heading));
            double far = Math.min(sizeX / Math.max(1e-6, c), sizeY / Math.max(1e-6, s)) / 2 + inches;
            return new Vec2(here.x + far * Math.cos(way), here.y + far * Math.sin(way));
        }

        /** Whether something that stands on the field is right in front of the robot. It may be a few inches off its place. */
        private boolean isAtSomething() {
            Vec2 it = inFront(0);
            if (Math.max(Math.abs(it.x), Math.abs(it.y)) > Game.FIELD_WALL - AT_IT) return true;
            for (Obstacle o : obstacles) if (o.distanceTo(it.x, it.y) < AT_IT) return true;
            return false;
        }

        /**
         * Whether something that stands on the field is right beside the robot, on its left side with 1, and on its right one with -1. If the robot
         * isn't exactly where it thinks, one of its corners may slide along that.
         */
        private boolean isBesideWhatItKnows(double side) {
            Pose here = pose();
            for (double x = -sizeX / 2; x <= sizeX / 2; x += sizeX / 8) {
                Pose it = here.plusLocal(new Pose(x, side * sizeY / 2, 0));
                if (Math.max(Math.abs(it.x), Math.abs(it.y)) > Game.FIELD_WALL - BESIDE_IT) return true;
                for (Obstacle o : obstacles) if (o.distanceTo(it.x, it.y) < BESIDE_IT) return true;
            }
            return false;
        }

        /** Whether it has held somebody up for so long that this is about to be a foul. */
        private boolean pushesTooLong(double now) {
            double dt = now - ranAt;
            ranAt = now;
            if (pushedAt != null && pushedAt.distanceTo(pose()) > FURTHER) {
                pushedAt = null;
                letGo = false;
            }
            // Right at its goal it has no way any more, and gives up by itself after a second.
            if (follower.mode() != PathFollower.Mode.PATH || !follower.isHeldUp() && !follower.getsNowhere()) return false;
            if (pushedAt == null) {
                pushedAt = pose();
                pushed = 0;
            }
            if (!letGo) pushedTo = follower.wayOn();
            pushed += dt;
            return pushed > LETS_GO;
        }

        /** Goes around whoever it could not push aside. If that doesn't work either, or if there is no way around, it goes back. */
        private void letsGo() {
            if (!letGo && goesAround()) {
                letGo = true;
                pushed = LETS_GO - ONCE_MORE;
                return;
            }
            follower.hold(farBehind(), clock.seconds());
            backUntil = clock.seconds() + GOES_FOR;
            noWay = true;
            foundNone();
            refuses();
        }

        /** Somewhere behind the robot, as far away from where it began to push as it has to go, or as far as it can. */
        private Pose farBehind() {
            Pose here = pose(), best = here;
            for (int turn : BEHIND) {
                if (model.plain && turn != 0) break; // it only gets away straight
                double away = here.heading + (Math.cos(pushedTo - here.heading) > 0 ? Math.PI : 0);
                double back = model.plain ? away : pushedTo + Math.PI + Math.toRadians(turn);
                for (int i = 2; best.distanceTo(pushedAt) < FURTHER + 2; i += 2) {
                    Pose there = new Pose(here.x + i * Math.cos(back), here.y + i * Math.sin(back), here.heading);
                    if (Math.max(Math.abs(there.x), Math.abs(there.y)) > Game.FIELD_WALL - Math.hypot(sizeX, sizeY) / 2) break;
                    boolean touches = false;
                    for (Obstacle o : obstacles) touches |= o.touches(there, sizeX, sizeY, 0);
                    if (touches) break;
                    if (there.distanceTo(pushedAt) > best.distanceTo(pushedAt)) best = there;
                }
            }
            return best;
        }

        /** Stops in front of another robot, and goes on when that is gone. If it doesn't go away by itself, this one goes around it. */
        private void looksOut(double now) {
            double from = follower.distanceAlongPath();
            Pose here = pose();
            double free = lookout.free(follower.path(), from, here, follower::comes, traffic.others(), now);
            follower.stopsAt(free);
            double unknown = lookout.seen(follower.path(), from, here, now), tight = lookout.tight();
            if (tight < unknown || tight < from + BRAKES) follower.slowsAt(tight, Lookout.GENTLY);
            else follower.slowsAt(unknown, lookout.slowly());
            boolean slow = now > looksAgain && velocity().speed() < SLOW_ENOUGH;
            if (!model.plain && slow && lookout.isBlind() && looksFirst(from, here, now)) return; // one with plain wheels looks ahead anyway
            if (free == Double.MAX_VALUE) heldUpSince = Double.NaN;
            else if (Double.isNaN(heldUpSince)) heldUpSince = now;
            boolean mayGo = lookout.itMoves() && now - heldUpSince < YIELDS;
            if (free == Double.MAX_VALUE || mayGo || now - lookedAt < AGAIN) return;
            WayFinder known = met.isEmpty() ? wayFinder() : wayFinder().besides(met);
            double[] comes = new double[POINTS];
            follower.comes((follower.path().length() - from) / (POINTS - 1), comes);
            straightOn = comes[POINTS - 1];
            if (free <= from && follower.isTurningOnTheSpot()) stopsTurning(now);
            boolean past = findsPast(known.with(lookout), "another robot", mostAround(now));
            lookedAt = now;
            if (past || velocity().speed() > MOVES) return;
            double turn = lookout.turnsToLook(here, this::hasRoomToTurn);
            if (turn != 0) turnsToLook(turn, here, now);
            else checks(here, now);
        }

        /** Somebody has come so close that the corners of this robot with plain wheels would touch them if it turned on. */
        private void stopsTurning(double now) {
            double turns = velocity().omega;
            follower.hold(turned(pose().heading + turns * Math.abs(turns) / (2 * STOPS_TURNING * model.maxAccelW)), now);
            looksAt = now;
            checksAgain = now + LOOKS_FOR;
        }

        /** At the end of its way, a robot with plain wheels turns on the spot. */
        private void looksWhileItTurns(double now) {
            Pose here = pose();
            double turn = Angles.wrap(goal.heading - here.heading);
            if (Math.abs(turn) < TURNS_ON || lookout.canTurn(here, turn, traffic.others(), now)) return;
            if (Double.isNaN(heldUpSince)) heldUpSince = now;
            straightOn = 0;
            stopsTurning(now);
            lookedAt = now;
        }

        private void turnsToLook(double turn, Pose here, double now) {
            follower.hold(turned(here.heading + turn), now);
            looksAt = now;
            checksAgain = now + LOOKS_FOR + LOOKS_LONGER * Math.abs(turn);
        }

        /** While somebody is in the way, it looks now and then whether everybody else is still there. */
        private void checks(Pose here, double now) {
            if (now < checksAgain) return;
            double turn = lookout.turnsToCheck(here, goal, traffic.others(), this::hasRoomToTurn);
            if (turn != 0) {
                turnsToLook(turn, here, now);
                return;
            }
            // Maybe somebody else has left, but it has stopped where it can't turn. That may be right beside the one in its way.
            if (now - heldUpSince < GOES_BACK || lookout.turnsToCheck(here, goal, traffic.others(), any -> true) == 0) return;
            Pose room = roomToTurn(here, Lookout.ROOM);
            if (room == null || room == here || !lookout.knows(room, here, now)) return;
            follower.hold(room, now);
            looksAt = now;
            checksAgain = now + LOOKS_FOR;
        }

        /** Somebody may stand in front of the robot where no camera has looked. If it can see that by turning on the spot, it does so first. */
        private boolean looksFirst(double from, Pose here, double now) {
            double turn = lookout.turnsToSee(here, this::hasRoomToTurn);
            if (turn == 0) return false;
            ahead = follower.path();
            aheadFrom = from;
            looksUntil = now + LOOKS_FOR + LOOKS_LONGER * Math.abs(turn);
            looksTo = here.heading + turn;
            follower.hold(turned(looksTo), now);
            return true;
        }

        /** Once it has seen the floor in front of it, or after a while, it finds a way from there. */
        private void looksAhead(double now) {
            Pose here = pose();
            lookout.seen(ahead, aheadFrom, here, now);
            boolean looks = Math.abs(Angles.wrap(looksTo - here.heading)) > LOOKS_THERE || lookout.seesMoreSoon(here);
            if (lookout.isBlind() && looks && now < looksUntil) return;
            ahead = null;
            looksAgain = now + LOOKS_FOR;
            if (!finds(null)) looksAt = now; // somebody stands in the way, and there is none past
        }

        private boolean hasRoomToTurn(double turn) {
            return Drive.this.hasRoomToTurn(turn, lookout);
        }

        /** While it waits for another robot, it asks again and again whether it can go on. */
        private void looksAtIt(double now) {
            if (now - lookedAt < AGAIN) return;
            WayFinder known = met.isEmpty() ? wayFinder() : wayFinder().besides(met);
            boolean past = findsPast(known.with(lookout), "another robot", mostAround(now));
            if (!past && !tooLong && !areAll(taken())) past = finds(known.with(lookout), "another robot");
            if (past) looksAt = Double.NaN;
            else checks(pose(), now);
            lookedAt = now;
        }

        /**
         * The team has named other things since it set out. If one of them stands in its way, or right beside it, it looks for another way. If
         * there is none, it goes on as far as it can.
         */
        private void staysAway() {
            named = avoided;
            Path way = follower.path();
            double from = follower.distanceAlongPath();
            if (freeUpTo(way, from, CLOSE) == way.length()) return;
            boolean fits = freeUpTo(way, from, 0) == way.length();
            if (!fits) follower.stopsAt(freeUpTo(way, from, BEFORE)); // while it looks for another way
            if (finds(NAMED) || fits) return;
            waits = true;
            double to = freeUpTo(way, from, BEFORE), end = 0;
            if (model.plain) {
                Path shorter = worksOut(() -> Lead.until(way, from, to, pose()));
                if (shorter == null) follower.hold(pose(), clock.seconds());
                else follower.follow(shorter, clock.seconds(), volts);
                return;
            }
            for (Path leg : way.legs()) {
                end += leg.length();
                if (end > from) break;
            }
            int n = (int) (Math.min(to, end) - from) + 1; // points, an inch apart
            if (n < 3) {
                follower.hold(pose(), clock.seconds());
                return;
            }
            double[] x = new double[n], y = new double[n], heading = new double[n];
            PathSample at = new PathSample();
            for (int i = 0; i < n; i++) {
                way.sample(from + i, at);
                x[i] = at.x;
                y[i] = at.y;
                heading[i] = at.heading;
            }
            Path shorter = worksOut(() -> Path.along(x, y, heading));
            follower.follow(shorter, clock.seconds(), volts);
        }

        /** How far the robot can go on its way, from so many inches on, until it is so close to something that the team has named. */
        private double freeUpTo(Path way, double from, double room) {
            PathSample at = new PathSample();
            for (double s = from; s < way.length() + 1; s++) {
                way.sample(Math.min(s, way.length()), at);
                Pose there = new Pose(at.x, at.y, at.heading);
                for (Obstacle o : named) if (o.touches(there, sizeX, sizeY, room)) return Math.max(from, s - 1);
            }
            return way.length();
        }
    }

    /** Drives over balls, see {@link Drive#overBalls}. */
    public final class OverBalls extends DriveCommand {
        /**
         * Every so many seconds it asks again which way is the best one now, but not when the next ball is closer than so many inches. Another way
         * has to be better by so many seconds.
         */
        private static final double AGAIN = 0.4, CLOSE = 6, BETTER = 0.3;

        /** Its way is good for the place where it goes afterwards. If that is another one now, by more than so many inches, it takes a new way. */
        private static final double ELSEWHERE = 24;

        /**
         * While it is on no good way, it asks every so many seconds. So it does if a ball turns up on its way that it hasn't known before, no more
         * than so many inches further on. It would race over that.
         */
        private static final double SOON = 0.15, AHEAD = 40;

        /** Each more ball is worth so many seconds. With so few in the robot, one is worth twice as many. */
        private static final double WORTH = 3;
        private static final int FEW = 2;

        /**
         * If it doesn't face where its way begins, by more than so many radians, it turns on the spot first, until it is so close. That takes no
         * longer than so many seconds.
         */
        private static final double TURNS_FIRST = 0.35, TURNED = 0.15, TURNS_FOR = 1.5;

        /** It has arrived when no more than so many inches of its way are left. */
        private static final double ARRIVED = 0.5;

        /** If a ball still rolls to where the robot will take it, the robot waits so many inches before that. A camera sees it come from there. */
        private static final double WAITS = 14;

        /** Its ways are so many inches further away from other robots than they have to. One that is in the way gets so many seconds to leave. */
        private static final double ASIDE = 1, YIELDS = 0.4;

        /**
         * When it knows of no ball, it goes where it can look for some, or only turns. It stands there for so many seconds, because pictures are
         * blurred while it turns. It is there once it is so close, in radians, or after so many seconds.
         */
        private static final double LOOKS_FOR = 0.25, LOOKS_THERE = 0.1, LOOKS_AT_MOST = 1;

        /** Once it has taken so many balls, it doesn't look for more if it sees none. */
        private static final int ENOUGH = 2;

        /** If no camera has seen the floor for so many seconds, it gives up. */
        private static final double BLIND = 1;

        /** Where it has no room to turn, it first goes to where it has, see {@link Drive#roomToTurn}. When it is nearly there, it begins to look. */
        private static final double NEARLY = 0.6;

        /**
         * At a wall it leans on that, because it aims so many inches further. Otherwise it might stop a little too early for its intake. But it
         * stays so many inches away from whatever else stands on the field. So it may have to aim less far there, by so many inches each time.
         */
        private static final double LEANS = 1.5, STAYS_AWAY = 0.5, LESS = 0.25;

        private final Predicate<SeenBall> which;
        private final IntSupplier more;
        private final double sizeX, sizeY;
        private Supplier<List<Pose>> next = Collections::emptyList;
        private final List<SeenBall> wanted = new ArrayList<>(), unwanted = new ArrayList<>(), known = new ArrayList<>(), news = new ArrayList<>();
        private Lookout lookout;
        private WayToBalls.Found way; // or null
        private Pose leadsTo; // where the robot thought to go after this way, or null
        private double askedAt, waitsUntil; // it stands in front of a ball at a wall until then, or NaN
        private double heldUpSince; // another robot is in its way since then, or NaN
        private double turnsUntil; // it turns to where its way begins until then, or NaN
        private double sawAt; // a camera has seen the floor then
        private double looksTo, looksSince, looksUntil; // it turns there to look for balls
        private Pose turnsAt;
        private int had; // so many balls were in the robot when this began
        private boolean done;
        private String failure;

        OverBalls(Predicate<SeenBall> which, IntSupplier more) {
            this.which = which;
            this.more = more;
            sizeX = length > 0 ? length : LARGEST;
            sizeY = width > 0 ? width : LARGEST;
            named("over balls");
        }

        /** Where the robot goes afterwards. So it may take the balls first that are further away from there. */
        public OverBalls onTheWayTo(Supplier<Vec2> place) {
            return onTheWayToOne(() -> {
                Vec2 there = place.get();
                return there == null ? Collections.emptyList() : Collections.singletonList(new Pose(there.x, there.y, Double.NaN));
            });
        }

        /**
         * The same for a robot that goes to one of several places afterwards, whichever it reaches soonest. It also counts how far the robot has to
         * turn there. The first one is the usual one.
         */
        public OverBalls onTheWayToOne(Supplier<List<Pose>> places) {
            next = places;
            return this;
        }

        @Override
        protected void start() {
            way = null;
            askedAt = Double.NEGATIVE_INFINITY;
            waitsUntil = turnsUntil = looksUntil = heldUpSince = Double.NaN;
            done = false;
            failure = null;
            had = traffic.holds();
            if (!canGo()) return;
            if (model.plain && Math.abs(Math.cos(intake.faces)) < 0.5) {
                if (misled == null) {
                    misled = "overBalls(...) needs an intake in front of the robot or behind it. With plain wheels, it can't drive to the side.";
                }
                refuses();
                return;
            }
            scheduler().takeTurn();
            byHand = false;
            lookout = newLookout(sizeX, sizeY);
            lookout.ask();
            sawAt = clock.seconds();
            if (!traffic.floor().sees()) ends("no camera");
            else stopsHere();
        }

        private void ends(String why) {
            failure = why;
            done = true;
            stopsHere(); // if it is full, it must not drive over one more
        }

        /** Stops as soon as it can. */
        private void stopsHere() {
            Pose here = pose();
            Twist goes = withoutSwing().rotate(here.heading);
            double further = goes.speed() / (2 * tuning.grip * Math.min(model.maxBrakeX, model.maxBrakeY));
            follower.hold(new Pose(here.x + further * goes.vx, here.y + further * goes.vy, here.heading), clock.seconds());
        }

        @Override
        protected void run() {
            int most = more.getAsInt();
            wanted.clear();
            unwanted.clear();
            for (SeenBall b : traffic.balls()) (which.test(b) ? wanted : unwanted).add(b);
            List<Pose> places = next.get();
            scheduler().takeTurn();
            double now = clock.seconds();
            if (done || hasRefused()) return;
            if (traffic.floor().sees()) sawAt = now;
            if (most <= 0) {
                if (!goesPast(now)) ends(null);
            } else if (now - sawAt > BLIND) {
                ends("no camera"); // its cable is loose
            } else if (now < waitsUntil) {
                return;
            } else if (way == null) {
                if (wanted.isEmpty() || now - askedAt < SOON || !finds(most, places, false)) looksAround(now);
            } else if (!Double.isNaN(turnsUntil)) {
                if (now < turnsUntil && Math.abs(Angles.wrap(way.path.start().heading - pose().heading)) > TURNED) return;
                turnsUntil = Double.NaN;
                follower.follow(way.path, now, volts);
            } else {
                drives(now, most, places);
            }
        }

        private void drives(double now, int most, List<Pose> places) {
            boolean on = follower.mode() == PathFollower.Mode.PATH;
            double from = on ? follower.distanceAlongPath() : way.path.length();
            if (way.path.length() - from < ARRIVED) {
                if (way.waits > 0 && Double.isNaN(waitsUntil)) {
                    leans(now);
                    return;
                }
                // It has stood in front of these for long enough. If one is still there, a camera sees that later.
                for (SeenBall b : way.balls) if (way.waits > 0 && wanted.contains(b) && b.comesIn(now) == 0) traffic.stoodBefore(b, pose());
                waitsUntil = Double.NaN;
                if (way.many == 0) looksFrom(way.path.end(), now);
                way = null;
                return;
            }
            WayToBalls planner = planner();
            double free = lookout.free(way.path, from, pose(), follower::comes, traffic.others(), now);
            double full = planner.endsBefore(way, from, AHEAD, wanted, most);
            follower.stopsAt(Math.min(Math.min(free, full), way.waitsFor(from, now, WAITS)));
            if (free == Double.MAX_VALUE) heldUpSince = Double.NaN;
            else if (Double.isNaN(heldUpSince)) heldUpSince = now;
            boolean heldUp = free < Double.MAX_VALUE && !(lookout.itMoves() && now - heldUpSince < YIELDS);
            List<SeenBall> there = new ArrayList<>(wanted), inside = traffic.inside();
            boolean isOver = planner.past(way, from, inside) > from; // a ball that may not really be in yet
            // The driver watches the robot meanwhile. So it only goes slowly where it can't see what is right in front of it.
            lookout.seen(way.path, from, pose(), now);
            double unseen = from + lookout.seenAhead();
            if (isOver && unseen > from) follower.slowsAt(from, WayToBalls.OVER_ONE);
            else follower.slowsAt(unseen, Lookout.SLOWLY);
            if (on) passesSlowly();
            there.addAll(inside); // it may have the next one already
            boolean good = !heldUp && planner.isStillGood(way, from, there, unwanted);
            if (good && (isOver || way.next(from, inside) - from < CLOSE)) return;
            int left = way.ballsLeft(from, inside);
            good &= left <= most; // if another ball has got in by the way, it needs one less
            news.clear();
            if (good && most > left) for (SeenBall b : wanted) if (!known.contains(b)) news.add(b);
            if (now - askedAt < (heldUp || good && !planner.passesOver(way, from, AHEAD, news) ? AGAIN : SOON)) return;
            if (finds(most, places, good) || good) return;
            way = null;
            stopsHere();
        }

        /** It stands at a wall for a while, or in front of something else, until the balls there are in. */
        private void leans(double now) {
            waitsUntil = now + way.waits;
            Pose end = way.path.end();
            double c = Math.cos(end.heading + intake.faces), s = Math.sin(end.heading + intake.faces);
            for (double on = LEANS; on > 0; on -= LESS) {
                Pose further = new Pose(end.x + on * c, end.y + on * s, end.heading);
                if (!canLean(further)) continue;
                follower.hold(further, now);
                return;
            }
        }

        /** Whether it touches nothing there but a wall. */
        private boolean canLean(Pose there) {
            for (Obstacle o : obstacles) if (o.touches(there, sizeX, sizeY, STAYS_AWAY)) return false;
            for (Obstacle o : avoided) if (o.touches(there, sizeX, sizeY, STAYS_AWAY)) return false;
            return lookout.isFreeGoal(there, traffic.others());
        }

        /**
         * It seems to have as many balls as it may take. But some intakes get hold of a ball only right above its middle, and the ball may lie a
         * little further away than the robot thinks. So it goes on until it is far enough past the last one.
         */
        private boolean goesPast(double now) {
            if (way == null || !Double.isNaN(turnsUntil)) return false;
            if (!Double.isNaN(waitsUntil)) return now < waitsUntil;
            boolean on = follower.mode() == PathFollower.Mode.PATH;
            double from = on ? follower.distanceAlongPath() : way.path.length();
            if (way.waits > 0 && way.path.length() - from < ARRIVED) {
                leans(now);
                return true;
            }
            if (!on) return false;
            WayToBalls planner = planner();
            double to = planner.past(way, from, traffic.inside());
            double free = lookout.free(way.path, from, pose(), follower::comes, traffic.others(), now);
            if (way.waits > 0 && way.path.length() - to < 1) to = way.path.length();
            double full = planner.endsBefore(way, from, AHEAD, wanted, 0);
            if (to - from < 0.1 || free < to || full < from + 0.3) return false;
            follower.stopsAt(Math.min(free, full));
            return true;
        }

        private WayToBalls planner() {
            Pose here = pose();
            List<Obstacle> robots = lookout.around(traffic.others(), here.x, here.y, withoutSwing().speed(), clock.seconds(), ASIDE);
            List<Obstacle> all = new ArrayList<>(obstacles);
            all.addAll(avoided);
            all.addAll(robots);
            WayFinder finder = robots.isEmpty() ? wayFinder() : wayFinder().besides(robots);
            return new WayToBalls(intake, Game.FIELD_WALL, all, finder.with(lookout), lookout, model, tuning, volts);
        }

        /**
         * Finds a way over the balls that it knows of now, and sets out on it. If it is on one that is still good, the new one has to be better.
         */
        private boolean finds(int most, List<Pose> places, boolean good) {
            boolean goes = way != null && follower.mode() == PathFollower.Mode.PATH;
            double from = goes ? follower.distanceAlongPath() : 0;
            double left = goes ? way.secondsLeft(from) - WORTH * way.ballsLeft(from, traffic.inside()) : 0;
            known.clear();
            known.addAll(wanted);
            Soon soon = new Soon();
            WayToBalls.Found found = finds(most, places, soon);
            if (found != null && soon.hasMissed(found.path)) found = finds(most, places, new Soon());
            double now = askedAt = clock.seconds();
            if (found == null) return false;
            Pose place = places.isEmpty() ? null : places.get(0);
            boolean elsewhere = place == null || leadsTo == null ? place != leadsTo : place.distanceTo(leadsTo) > ELSEWHERE;
            if (goes && good && !elsewhere) {
                if (found.seconds - WORTH * found.many > left - BETTER) return true;
            } else if (traffic.holds() > had && found.more > (traffic.holds() - had < FEW ? 2 : 1) * WORTH * found.many) {
                ends(null); // what is left is too far away
                return true;
            }
            way = found;
            leadsTo = place;
            waitsUntil = turnsUntil = looksUntil = heldUpSince = Double.NaN;
            double start = found.path.start().heading;
            if (Math.abs(Angles.wrap(start - pose().heading)) > TURNS_FIRST) {
                turnsUntil = now + TURNS_FOR;
                follower.hold(turned(start), now);
            } else {
                follower.follow(found.path, now, volts);
            }
            return true;
        }

        private WayToBalls.Found finds(int most, List<Pose> places, Soon soon) {
            double battery = volts, until = takes;
            Supplier<WayToBalls.Found> looks = planner().over(soon.pose, soon.velocity, wanted, unwanted, most, WORTH, places);
            return thinks(() -> {
                WayToBalls.Found its = looks.get();
                if (its != null && soon.goesOnTo(its.path)) its = its.after(soon.lead, until);
                if (its != null) follower.getReady(its.path, battery);
                return its;
            });
        }

        /** It knows of no ball that it can get. So it looks where it hasn't looked for some lately, again and again. */
        private void looksAround(double now) {
            Pose here = pose();
            if (now < looksUntil) {
                if (Math.abs(Angles.wrap(looksTo - here.heading)) > LOOKS_THERE || here.distanceTo(turnsAt) > NEARLY) looksSince = now;
                if (now - looksSince < LOOKS_FOR) return;
            }
            if (traffic.holds() - had >= ENOUGH) {
                ends(null);
                return;
            }
            double around = cornersAreAway() + roomForTurning(), battery = volts;
            Pose room = roomToTurn(here, 0);
            if (room != null && room != here) {
                looksFrom(room, now);
                return;
            }
            Twist moves = velocity();
            Supplier<List<Pose>> places =
                    traffic.looksForBallsNext(here, (x, y) -> canTurn(x, y, x == here.x && y == here.y ? around : around + SURELY, 0), model.plain);
            WayToBalls planner = planner();
            List<Obstacle> others = WayToBalls.around(unwanted);
            Pose[] stays = {null};
            WayToBalls.Found found = thinks(() -> {
                for (Pose p : places.get()) {
                    if (p.x == here.x && p.y == here.y) {
                        stays[0] = p;
                        return null;
                    }
                    WayToBalls.Found its = planner.to(p, here, moves, others);
                    if (its == null) continue;
                    follower.getReady(its.path, battery);
                    return its;
                }
                return null;
            });
            now = clock.seconds();
            if (found != null) {
                way = found;
                waitsUntil = turnsUntil = looksUntil = heldUpSince = Double.NaN;
                follower.follow(found.path, now, volts);
            } else if (stays[0] != null) {
                looksFrom(model.plain ? turned(stays[0].heading) : stays[0], now);
            } else {
                ends("no ball");
            }
        }

        /** Turns to look for balls, at a place right here. */
        private void looksFrom(Pose place, double now) {
            looksTo = place.heading;
            turnsAt = place;
            looksSince = now;
            looksUntil = now + LOOKS_AT_MOST;
            follower.hold(place, now);
        }

        @Override
        protected boolean isDone() {
            return done || hasRefused();
        }

        /** Why it has ended although there was more to do: "no camera" sees the floor, there is "no ball" in sight, or null. */
        @Override
        public String failure() {
            return failure != null ? failure : super.failure();
        }
    }

    private final class FollowCommand extends DriveCommand {
        private final Path path;
        private final List<PathEvent> events;
        private int next;
        private final List<Command> going = new ArrayList<>();
        private double reached;

        FollowCommand(Path path) {
            this.path = path;
            events = path.events();
            List<Object> all = new ArrayList<>();
            all.add(path);
            for (PathEvent e : events) {
                needs(e.command.needs().toArray());
                all.add(e.command);
            }
            doing(all.toArray());
        }

        @Override
        protected void start() {
            scheduler().takeTurn();
            byHand = false;
            next = 0;
            reached = 0;
            going.clear();
            if (canGo()) follower.follow(path, clock.seconds(), volts);
            else next = events.size();
        }

        @Override
        protected void run() {
            scheduler().takeTurn();
            boolean arrived = follower.isDone() || follower.mode() != PathFollower.Mode.PATH;
            reached = arrived ? Double.MAX_VALUE : Math.max(reached, follower.distanceAlongPath());
            while (next < events.size() && events.get(next).distance <= reached) {
                Command c = events.get(next++).command;
                // A new command takes over from an earlier one that uses the same mechanism.
                for (int i = going.size() - 1; i >= 0; i--) {
                    for (Object need : c.needs()) {
                        if (going.get(i).needs().contains(need)) {
                            endChild(going.remove(i), true);
                            break;
                        }
                    }
                }
                going.add(c);
                startChild(c);
            }
            for (int i = 0; i < going.size(); i++) {
                if (stepChild(going.get(i))) endChild(going.remove(i--), false);
            }
        }

        @Override
        protected boolean hasMore() {
            return next < events.size();
        }

        @Override
        protected void end(boolean interrupted) {
            super.end(interrupted);
            for (Command c : going) endChild(c, true);
            going.clear();
        }
    }

    /** Drives with joysticks. Get one from {@link Drive#sticks}. */
    public final class StickDrive extends Command {
        private final Newest<DoubleSupplier> forward, left, turn;
        private double driverHeading = Math.PI / 2;
        private boolean fieldCentric = true;
        private boolean keepHeading = true;
        private Newest<Supplier<Vec2>> aim;
        private double aimOffset;
        private BrakeAssist brakes; // or null
        private Newest<DoubleSupplier> slow = new Newest<>(() -> 1);
        private double share = 1; // what that has said last
        private boolean waiting;

        private StickDrive(DoubleSupplier forward, DoubleSupplier left, DoubleSupplier turn) {
            this.forward = new Newest<>(forward);
            this.left = new Newest<>(left);
            this.turn = new Newest<>(turn);
            needs(Drive.this);
            named("sticks");
            isSet();
        }

        /** Two of these do the same if somebody has made them in the same way. */
        private StickDrive isSet() {
            doing(forward, left, turn, driverHeading, fieldCentric, keepHeading, aim, aimOffset, brakes != null, slow);
            return this;
        }

        /**
         * Which way the driver looks across the field, in degrees: 90 from the red side, which is the
         * default, and -90 from the blue side. "Forward" on the stick is then always away from the driver.
         *
         * <p>If nobody has said where the robot is, it is taken to face the same way as the driver when INIT is pressed.
         *
         * <p>With plain wheels, a robot can't go to the side. So "forward" is always its own front then, and this only says which way it faces at
         * INIT.
         */
        public StickDrive driverFacing(double degrees) {
            driverHeading = Math.toRadians(degrees);
            if (!told && !looping) {
                setHeading(degrees);
                told = false; // it is only a guess, and the next call may know better
                assumed = true;
            }
            return isSet();
        }

        /** "Forward" on the stick means the robot's own front instead. */
        public StickDrive robotCentric() {
            fieldCentric = false;
            return isSet();
        }

        /** Lets the robot's heading drift freely when the turn stick is centered. */
        public StickDrive freeHeading() {
            keepHeading = false;
            return isSet();
        }

        /** Keeps the front of the robot aimed at a point while the driver moves around. */
        public StickDrive aimAt(Vec2 point) {
            return aimAt(() -> point, 0);
        }

        /**
         * Keeps part of the robot aimed at a point that may change. While that is null, the driver turns the robot.
         *
         * @param offsetDegrees 0 aims the front, 180 the back, 90 the left side
         */
        public StickDrive aimAt(Supplier<Vec2> point, double offsetDegrees) {
            aim = new Newest<>(point);
            aimOffset = Math.toRadians(offsetDegrees);
            return isSet();
        }

        /**
         * Slows the robot down to a crawl right before it would run into something that stands on the field, such as the frame of the HIVE. It
         * slides along things then. This only works while the robot knows where it is: after an autonomous, or with a camera.
         */
        public StickDrive brakesForObstacles() {
            brakes = new BrakeAssist();
            return isSet();
        }

        /** Multiplies the driver's speed, such as {@code () -> gamepad1.left_bumper ? 0.4 : 1}. */
        public StickDrive speed(DoubleSupplier multiplier) {
            slow = new Newest<>(multiplier);
            return isSet();
        }

        @Override
        protected void start() {
            scheduler().takeTurn();
            // After goTo, for example, the robot keeps holding its place until the driver moves a stick, or wants it to aim.
            waiting = follower.mode() == PathFollower.Mode.HOLD;
            if (!waiting) takeOver();
        }

        private void takeOver() {
            waiting = false;
            follower.idle();
            byHand = true;
            lockedHeading = Double.NaN;
            turnReleasedAt = clock.seconds(); // it may still turn
        }

        @Override
        protected void run() {
            // First everything that the team's code has to say, because that may take its time.
            double k = slow.get().getAsDouble(), f = out(forward), aside = out(left), t = shape(out(turn));
            Vec2 point = aim == null ? null : aim.get().get();
            scheduler().takeTurn();
            if (isNumber(k, "The number in speed(...)")) share = k;
            k = share;
            t *= k;
            if (point != null && !isNumber(point.x + point.y, "The point in aimAt(...)")) point = null;
            // Plain wheels only drive ahead and back. So "forward" is always the robot's own front, and the stick can't make it go to the side.
            boolean byField = fieldCentric && !model.plain;
            double l = model.plain ? 0 : aside, far = Math.hypot(f, l);
            double fast = far > 0 ? k * shape(far) / far : 0; // how far the stick is out makes the speed, whichever way it points
            f *= fast;
            l *= fast;
            if (waiting) {
                if (f == 0 && l == 0 && t == 0 && shape(aside) == 0 && point == null) return;
                takeOver();
            }
            Pose p = pose();
            boolean blind = isBlind();
            double facing = blind ? spare.heading() : p.heading;
            headingLost = byField && Double.isNaN(facing);
            boolean onField = byField && !headingLost;
            double a = onField ? driverHeading - facing : 0;
            handForward = f * Math.cos(a) - l * Math.sin(a);
            handLeft = f * Math.sin(a) + l * Math.cos(a);
            handTurn = t;
            double now = clock.seconds();
            if (f != 0 || l != 0 || t != 0) stickMovedAt = now;
            boolean aims = point != null && !isLost();
            if (!trusted || blind || aims) {
                lockedHeading = Double.NaN;
            } else if (now - stickMovedAt > 0.5) {
                // Nobody is driving. Never push back against hands that turn the robot.
                lockedHeading = Double.NaN;
                return;
            } else if (t != 0 || !keepHeading) {
                lockedHeading = Double.NaN;
                turnReleasedAt = now;
            } else if (Double.isNaN(lockedHeading)
                    && (Math.abs(velocity().omega) < 0.4 || now - turnReleasedAt > 0.4)) {
                lockedHeading = p.heading;
            }
            if (!trusted || blind) return; // see handPowers
            double battery = Math.max(8, voltsNow), fastest = model.topSpeedForward(battery), turning = t * model.topSpeedTurn(battery);
            double facesIn = onField ? driverHeading : p.heading, c = Math.cos(facesIn), s = Math.sin(facesIn);
            double vx = (f * c - l * s) * fastest, vy = (f * s + l * c) * fastest; // along the field
            if (brakes != null && !isLost() && !estimator.isGuess()) {
                boolean isFree = !aims && Double.isNaN(lockedHeading);
                brakes.limit(vx, vy, isFree ? turning : 0, p, velocity().rotate(p.heading), length > 0 ? length : LARGEST, width > 0 ? width : LARGEST,
                        obstacles, tuning.hardestPush());
                vx = brakes.vx();
                vy = brakes.vy();
                if (isFree) turning = brakes.omega();
            }
            if (onField) follower.steer(vx, vy, true, turning);
            else follower.steer(vx * c + vy * s, vy * c - vx * s, false, turning);
            if (aims) follower.aimAt(point, aimOffset);
            else if (!Double.isNaN(lockedHeading)) follower.face(lockedHeading);
        }

        @Override
        protected void end(boolean interrupted) {
            scheduler().takeTurn();
            byHand = headingLost = false;
        }

        /** How far the driver pushes this stick. */
        private double out(Newest<DoubleSupplier> stick) {
            double far = stick.get().getAsDouble();
            return isNumber(far, "What a stick says") ? far : 0;
        }

        private double shape(double v) {
            double a = Math.abs(v);
            if (!(a >= 0.04)) return 0;
            a = Math.min(1, (a - 0.04) / 0.96);
            return Math.signum(v) * (0.25 * a + 0.75 * a * a * a);
        }
    }

    // ---- Every loop ------------------------------------------------------------------------------

    /** The program is about to run a loop itself. */
    void loopsAgain() {
        looping = true;
        isLeft = letGo = false;
    }

    /**
     * The next {@link #act} comes without the team's code, because that is busy with something else. Paths go on. A driver gets what the
     * sticks said last, but not for long.
     */
    void goesOnAlone(boolean forLong) {
        isLeft = forLong;
        if (brakes) follower.steer(0, 0, true, 0);
        if (!byHand) return;
        if (!forLong) {
            follower.steerAsBefore();
            return;
        }
        letGo |= handForward != 0 || handLeft != 0 || handTurn != 0;
        handForward = handLeft = handTurn = 0;
    }

    /** Reads the sensors and updates the pose. The robot calls this at the start of each loop. */
    void sense() {
        asked = follower.motorToAsk(clock.seconds());
        if (asked >= 0) {
            int port = cables.port(asked);
            follower.draws(drew = currentUnknown[port] ? Double.NaN : wheels.amps(port));
        }
        odometry.pushed(sent);
        askHubs(clock.seconds()); // when the odometry answers again, it matters what the motors did meanwhile
        odometry.update();
        double now = lookedAt = clock.seconds();
        askHubs(now);
        if (!odometry.readFailed()) {
            double before = sensedAt;
            sensedAt = now;
            checkCables(now, now - before);
            estimator.odometryDrifts(odometry.driftPerInch());
            Pose seen = estimator.pose();
            estimator.odometry(now, odometry.pose());
            if (odometry.restarted() || odometry.unseen() != null) carryOn(seen, before, now);
            else spare.follow(now, estimator.pose().heading, odometry.pose().heading, odometry.velocity().omega);
        } else if (isBlind()) {
            cables.pause();
        }
        sightings.clear();
        placed.clear();
        double facing = estimator.pose().heading;
        for (int i = 0; i < cameras.size(); i++) {
            int before = sightings.size();
            cameras.get(i).collect(map, sightings);
            if (needsCalibration(cameras.get(i))) continue;
            for (int k = before; k < sightings.size(); k++) {
                placed.add(sightings.get(k));
                if (!useCameras || !estimator.see(sightings.get(k))) continue;
                odometry.placed();
                cables.placed();
            }
        }
        if (Math.abs(Angles.wrap(estimator.pose().heading - facing)) > SURPRISE) {
            // The tags have shown that the robot is somewhere else and faces another way. Do not drive or turn back because of it.
            lockedHeading = Double.NaN;
            if (staying) follower.hold(estimator.pose(), now);
        }
        if (!sightings.isEmpty()) {
            inView = sightings.size();
            inViewAt = now;
            recentSightings.clear();
            recentSightings.addAll(sightings);
        } else if (now - inViewAt > 0.3) {
            inView = 0;
            recentSightings.clear();
        }
        volts = wheels.voltage();
        voltsNow = follower.voltage(clock.seconds(), volts);
        if (!remembers) return;
        // An OpMode in which nobody says anything about it has nothing to pass on.
        remembered = told || assumed || !estimator.isGuess() ? estimator : null;
        rememberedAt = Clock.SYSTEM.seconds();
        wasReplaced = odometry.isReplaced();
    }

    /** Notices when the hub of some drive motors does not answer, and when it was without power. */
    private void askHubs(double now) {
        boolean deaf = false;
        for (int i = 0; i < 4; i++) {
            int port = cables.port(i);
            deaf |= !wheels.listens(port);
            double lost = wheels.lostPowerAt(port);
            if (lost > lostPowerAt[i]) follower.wasOff(i, lost);
            lostPowerAt[i] = lost;
        }
        if (!deaf && !Double.isNaN(deafSince)) tellAll = true;
        if (!deaf) deafSince = Double.NaN;
        else if (Double.isNaN(deafSince)) deafSince = now;
        if (deaf) hearsWellAt = now + LEARNS_AFTER;
        if (now < hearsWellAt) follower.deaf();
    }

    /** Looks whether the robot goes where its motors push it, see {@link WiringCheck}. */
    private void checkCables(double now, double seconds) {
        if (cables.isTesting() || now - deafSince < SWITCHES_OFF) follower.waited(seconds);
        else if (seconds > HELD_UP) follower.waited(seconds - HELD_UP);
        cables.doesNothing(follower.deadMotor());
        cables.feels(follower.floorGrip(), follower.isHeldBack());
        PathFollower.Mode mode = follower.mode();
        // In a match, what moves a robot that only holds its place is another robot.
        boolean stays = mode == PathFollower.Mode.IDLE || mode == PathFollower.Mode.HOLD && cables.hasDriver();
        boolean drives = byHand ? now - stickMovedAt < LET_GO : !stays;
        WiringCheck.Finding found = null;
        if (now < hearsWellAt) cables.pause();
        else found = cables.listen(now, odometry, drives && trusted && own == null, byHand, follower.getsNowhere());
        if (cables.seemsDead() >= 0) follower.doubt(cables.seemsDead());
        // Once the robot is lost, nobody has to find out any more which odometry wheel has stopped.
        odometry.pushesAgainstWall(own == pushing || cables.isLost());
        odometry.doubtWheels(cables.isTesting() || cables.isLost() || now < hearsWellAt);
        if (found == null) return;
        if (found == WiringCheck.Finding.LOST) {
            trusted = false;
            release();
            refuses();
        }
        // Whatever the robot has learned about itself until now was wrong.
        follower.forget();
        if (found == WiringCheck.Finding.CABLES) {
            odometry.rollsAfterAll();
            Pose off = cables.isOff();
            if (off.x != 0 || off.y != 0) isAt(estimator.pose().plusLocal(off), now);
        }
        Arrays.fill(sent, 9);
    }

    /** The robot has found out by itself that it is somewhere else than it thought. */
    private void isAt(Pose p, double now) {
        boolean lost = estimator.isGuess();
        estimator.reset(p, odometry.pose(), now, 1, 0.03);
        if (lost) estimator.guess();
    }

    /**
     * The odometry has said nothing for a while and does not know exactly what the robot did in that time. How the robot turned, a gyro has
     * seen. On which way it drove, only its motors can tell, and if a driver kept driving for long, nobody can.
     */
    private void carryOn(Pose seen, double before, double now) {
        double seconds = now - before;
        Twist unseen = odometry.unseen();
        if (unseen == null) unseen = new Twist(Double.NaN, Double.NaN, spare.heading() - seen.heading); // it has started again
        boolean known = !Double.isNaN(unseen.omega), guessed = !byHand || seconds < PathFollower.BLIND_AFTER;
        Pose p = seen;
        if (guessed) {
            p = follower.guess(seen, before, now).end(unseen);
            arrives = follower.guessedSpeed();
        } else {
            if (!Double.isNaN(unseen.vx)) p = estimator.pose(); // as well as odometry wheels can tell it
            if (known) p = new Pose(p.x, p.y, seen.heading + unseen.omega);
        }
        boolean lost = estimator.isGuess();
        // The less that is certain, the more a camera may correct.
        estimator.reset(p, odometry.pose(), now, guessed ? 1 + 0.3 * p.distanceTo(seen) : Math.min(72, 1 + 40 * seconds),
                known ? 0.03 : Math.min(1, 0.03 + seconds));
        if (lost) estimator.guess();
    }

    /**
     * True while the robot goes by how far its drive wheels turn, because it has no odometry wheels, or because those do not answer. It
     * knows less well where it is then.
     */
    public boolean usesDriveWheels() {
        return odometry.usesDriveWheels();
    }

    /** True when the odometry has not said anything for a while. The robot then only follows the driver's sticks. */
    public boolean isBlind() {
        return lookedAt - sensedAt > PathFollower.BLIND_AFTER;
    }

    /**
     * Works out and sends the motor powers. The robot calls this at the end of each loop.
     *
     * @param others how hard the mechanisms pull on the battery, see {@link Mechanism#load}
     */
    void act(double others) {
        follower.othersPull(others);
        double now = clock.seconds();
        double[] p = powers(now);
        boolean changed = tellAll;
        tellAll = false;
        for (int i = 0; i < 4; i++) {
            if (own != null ? p[i] != sent[i] : matters(p[i], sent[i])) changed = true;
            else p[i] = sent[i];
        }
        double from = clock.seconds();
        if (changed) {
            cables.plug(p, ports);
            wheels.setPowers(ports[0], ports[1], ports[2], ports[3]);
            System.arraycopy(p, 0, sent, 0, 4);
        }
        // Telling one wheel after the other can take a hub some milliseconds. What counts is when half of them know.
        double when = (from + clock.seconds()) / 2;
        for (int i = 0; i < 4; i++) {
            if (wheels.listens(cables.port(i))) {
                really[i] = p[i];
                heardAt[i] = when;
            } else if (when - heardAt[i] > SWITCHES_OFF) {
                really[i] = Double.NaN;
            }
        }
        cables.sent(when, ports, follower.sent(when, really, volts));
    }

    private double[] powers(double now) {
        if (cables.isTesting()) return cables.powers(now, voltsNow);
        follower.blurs(arrives == null ? odometry.blur() : 0);
        follower.seesSlides(!odometry.usesDriveWheels());
        double[] p = follower.update(sensedAt, now, estimator.pose(), arrives == null ? odometry.velocity() : arrives, volts);
        arrives = null;
        if (byHand && (!trusted || isBlind() || now - deafSince > SWITCHES_OFF)) handPowers(p);
        if (own != null) ownPowers(p);
        else if (!byHand && !Double.isNaN(deafSince)) Arrays.fill(p, 0); // with some of its wheels alone, it would end up somewhere else
        return p;
    }

    /**
     * Whether a wheel needs this new power now. Writing it takes the hub over a millisecond, so a small change waits until it has
     * grown. The robot knows what its wheels really got, so nothing is lost. A wheel that begins or stops to brake does so at once.
     */
    private static boolean matters(double power, double before) {
        return Math.signum(power) != Math.signum(before) || Math.abs(power) >= 1 && power != before
                || Math.abs(power - before) > SMALLEST_CHANGE;
    }

    private void ownPowers(double[] p) {
        if (isLeft && own != pushing) {
            Arrays.fill(p, 0);
            return;
        }
        double[] theirs = own.get();
        for (int i = 0; i < 4; i++) p[i] = isNumber(theirs[i], "A power in wheelPowers(...)") ? Math.max(-1, Math.min(1, theirs[i])) : 0;
    }

    /**
     * Follows the sticks without the odometry, because that has failed or isn't tuned. A stick says how fast the robot should go, as a
     * share of what it can do. So these are the volts for that speed. It takes more of them to move the robot to the side than ahead, and
     * some to get it moving at all.
     */
    private void handPowers(double[] p) {
        double battery = Math.max(8, voltsNow), fastest = model.topSpeedForward(battery);
        byStick.leaveOut(follower.deadMotor());
        byStick.keepGoing(handForward * fastest, handLeft * fastest, handTurn * model.topSpeedTurn(battery), 0, battery, p);
        if (!tuning.limitsAcceleration() || isBlind() || cables.isLost()) {
            for (int i = 0; i < 4; i++) p[i] /= battery;
            return;
        }
        Twist now = velocity();
        double most = tuning.hardestPush(), ahead = (p[0] + p[1] + p[2] + p[3]) / 4;
        double left = model.plain ? 0 : (p[1] + p[2] - p[0] - p[3]) / 4;
        double f = MotorDriver.gently(ahead, now.vx, model.kSx, model.kVx, model.kAx * most) - ahead;
        double l = MotorDriver.gently(left, now.vy, model.kSy, model.kVy, model.kAy * most) - left;
        double bx = model.kVx * now.vx, by = model.plain ? 0 : model.kVy * now.vy, bw = model.kVw * now.omega;
        p[0] = drivers[0].power(p[0] + f - l, bx - by - bw, battery);
        p[1] = drivers[1].power(p[1] + f + l, bx + by + bw, battery);
        p[2] = drivers[2].power(p[2] + f + l, bx + by - bw, battery);
        p[3] = drivers[3].power(p[3] + f - l, bx - by + bw, battery);
        for (int i = 0; i < 4; i++) p[i] = Math.max(-1, Math.min(1, p[i]));
    }

    /** Switches the wheels off. */
    void off() {
        wheels.setPowers(0, 0, 0, 0);
        Arrays.fill(sent, 0);
    }

    /** Stops the wheels and cameras. Called when the OpMode ends. */
    void close() {
        release();
        wheels.setPowers(0, 0, 0, 0);
        for (TagCamera c : cameras) c.close();
    }

    /** Paths that commands have been made for, which the dashboard draws before the match starts. */
    public List<Path> plannedPaths() {
        return planned;
    }

    /** Tags in the cameras' newest pictures. */
    public List<TagSighting> recentSightings() {
        return recentSightings;
    }

    /** The powers sent last: front left, front right, back left, back right. */
    public double[] lastPowers() {
        return sent;
    }

    // ---- For telemetry and tuning ----------------------------------------------------------------

    /** The follower, for telemetry. */
    public PathFollower follower() {
        return follower;
    }

    /** Settings such as responsiveness. Change them in your Robot class. */
    public Tuning tuning() {
        return tuning;
    }

    public DriveModel model() {
        return model;
    }

    public Odometry odometry() {
        return odometry;
    }

    public Drivetrain wheels() {
        return wheels;
    }

    public List<TagCamera> cameras() {
        return cameras;
    }

    /** Tags seen by the cameras in this loop. */
    public List<TagSighting> sightings() {
        return sightings;
    }

    /** Only those from cameras of which the robot knows where they sit. From any other one it can't tell where on the field a tag is. */
    List<TagSighting> placedSightings() {
        return placed;
    }

    /** How many tags the cameras saw in their last pictures. */
    public int tagsInView() {
        return inView;
    }

    /**
     * Through a lens that nobody knows, everything looks too near or too far. The calibration finds out by how much, and where a camera sits
     * that nobody has measured.
     */
    private static boolean needsCalibration(TagCamera camera) {
        return !camera.mount().measured || !camera.knowsLens() && camera.mount().stretch == 0;
    }

    /** Which camera cannot be used before it has been calibrated, in words, or null. */
    String cameraToCalibrate() {
        for (int i = 0; i < cameras.size(); i++) {
            if (!needsCalibration(cameras.get(i))) continue;
            String name = "\"" + cameras.get(i).name() + "\"";
            return (cameras.get(i).mount().measured ? "The FTC SDK does not know the lens of " + name : "Nobody has measured where " + name + " sits")
                    + ", so the robot cannot use this camera yet. Run \"Lodestar 4: Calibrate Camera\" once.";
        }
        return null;
    }

    /** Which camera sends no pictures, in words, or null. */
    String silentCamera() {
        double now = clock.seconds();
        for (int i = 0; i < cameras.size(); i++) {
            double last = cameras.get(i).lastPicture();
            if (!(last == Double.NEGATIVE_INFINITY ? now - createdAt > COMES_UP : now - last > SILENT)) continue;
            return "\"" + cameras.get(i).name() + "\" sends no pictures. Check its cable, and then press INIT again.";
        }
        return null;
    }

    /** What the tags or the walls say is set up wrong about a camera, in words, or null when all is well. */
    public String cameraProblem() {
        for (int i = 0; i < cameras.size(); i++) {
            CameraReport report = estimator.report(cameras.get(i).mount());
            String problem = report == null ? null : report.problem();
            RobotWatcher floor = problem == null && cameras.get(i).mount().measured ? cameras.get(i).robots() : null;
            if (floor != null) problem = floor.problem();
            if (problem != null) return cameras.size() > 1 ? cameras.get(i).name() + ": " + problem : problem;
        }
        return null;
    }

    /** The battery's voltage when it was read last. */
    public double voltage() {
        return volts;
    }

    /** The battery's voltage at this moment. It drops by volts as soon as the wheels push, and it is read only now and then. */
    public double voltageNow() {
        return voltsNow;
    }

    @Override
    public String toString() {
        return "drive";
    }
}
