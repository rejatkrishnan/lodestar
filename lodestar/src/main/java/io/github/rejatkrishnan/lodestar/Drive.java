package io.github.rejatkrishnan.lodestar;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Newest;
import io.github.rejatkrishnan.lodestar.command.Scheduler;
import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.control.DriveModel;
import io.github.rejatkrishnan.lodestar.control.Drivetrain;
import io.github.rejatkrishnan.lodestar.control.MotorDriver;
import io.github.rejatkrishnan.lodestar.control.PathFollower;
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
import io.github.rejatkrishnan.lodestar.plan.BrakeAssist;
import io.github.rejatkrishnan.lodestar.plan.Lookout;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.plan.RobotWatcher;
import io.github.rejatkrishnan.lodestar.plan.Traffic;
import io.github.rejatkrishnan.lodestar.plan.WayFinder;
import io.github.rejatkrishnan.lodestar.season.Game;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.concurrent.CopyOnWriteArrayList;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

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
    private final List<TagSighting> sightings = new ArrayList<>();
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

    /**
     * When it turns next to a wall, the robot leaves so many inches between its corners and the wall, and up to so many more because it may
     * be off. If it seems to be so many inches too far outside, its coordinates don't count from the middle of the field.
     */
    private static final double CLEAR = 0.5, CLEAR_AT_MOST = 2.5, OUTSIDE = 12;

    private final WheelSolver byStick; // works out what the wheels have to do for a driver
    private final MotorDriver[] drivers = MotorDriver.forWheels();

    private final SpareGyro spare;
    final WiringCheck cables;
    private final double[] ports = new double[4]; // what the motors got, in the order of their names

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

    /** Where the other robots are, as far as anybody knows. */
    Traffic traffic;

    private List<Obstacle> avoided = Collections.emptyList(); // what else the team wants to stay away from
    private List<Obstacle> met = Collections.emptyList(); // what else has stood in the robot's way, on the way that it is on now
    private List<Obstacle> offLimits = Collections.emptyList(); // and where the robot has no business in this program
    private double looksAt = Double.NaN; // since when it stands and looks at another robot that is in its way, or NaN
    private WayFinder wayFinder; // null as long as nobody wants to know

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
     */
    Drive(Drivetrain wheels, Odometry odometry, int odometryWheels, DriveWheelOdometry encoders, SpareGyro spare, List<TagCamera> cameras,
            TagMap map, RobotCalibration calibration, Tuning tuning, Clock clock, boolean remembers) {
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
        this.byStick = new WheelSolver(model);
        cables = new WiringCheck(model, tuning, calibration.motorReversed, Math.max(0, odometryWheels), calibration.pods, spare.gyro(),
                encoders);
        if (remembers) remember(calibration);
        if (odometryWheels < 0 || !calibration.tuned) cables.switchOff();
        else if (encoders != null) encoders.leavesCablesToOthers();
        volts = voltsNow = wheels.voltage();
        odometry.update();
        lookedAt = sensedAt = clock.seconds();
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
     * <p>It stays 2 inches away from everything, and closer only where there is less room. So {@code size(...)} in Robot.java has to be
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
     * About how many seconds {@link #findWayTo} takes from one place, where the robot stands, to another one, or infinity if there is no way.
     * On average it is less than a tenth of a second off, if nothing holds the robot up.
     */
    public double secondsBetween(Pose from, Pose to) {
        return wayFinder().seconds(from, to, model, tuning, volts);
    }

    /** The same from where the robot is now. */
    public double secondsTo(Pose place) {
        return secondsBetween(pose(), place);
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

    private WayFinder wayFinder() {
        synchronized (lock) {
            if (wayFinder != null) return wayFinder;
            List<Obstacle> all = new ArrayList<>(obstacles);
            all.addAll(avoided);
            boolean known = length > 0 && width > 0;
            return wayFinder = new WayFinder(known ? length : LARGEST, known ? width : LARGEST, Game.FIELD_WALL, all, offLimits);
        }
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
     */
    public Command turnTo(double headingDegrees) {
        return goTo(() -> turned(Math.toRadians(headingDegrees))).named("turn to " + headingDegrees).doing(headingDegrees);
    }

    /** Turns on the spot to face a point on the field. At a wall it makes room for its corners, as {@link #turnTo} does. */
    public Command face(Vec2 point) {
        return goTo(() -> {
            Pose p = pose();
            for (int i = 0; i < 3; i++) p = turned(p.angleTo(point)); // from the place where it turns
            return p;
        }).named("face " + point).doing(point.x, point.y);
    }

    /** The robot turned to this heading where it stands, or a few inches further from a wall that its corners would touch. */
    private Pose turned(double heading) {
        Pose p = pose();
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
     *     right side. Without them, it takes the side to which it has to turn the least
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

    /** What {@link #findWayTo} deals with other robots like. */
    private enum Style { USUAL, SAFE, AGGRESSIVE }

    /** Goes there on a way that it finds itself, see {@link Drive#findWayTo(double, double, double)}. */
    public final class FindWay extends GoCommand {
        /** When it is so many inches away from its way, it finds a new one, but only after so many seconds. */
        private static final double LOST = 6, AGAIN = 0.3;

        /** What stands in its way without being on the map may be another robot. It is taken to be round, and so many inches thick. */
        private static final double THICK = 18;

        /** After so many of them, it gives up. */
        private static final int MOST = 5;

        /** If the team names something that leaves no way at all, it stops so many inches before that, and waits so many seconds. */
        private static final double BEFORE = 2, PATIENCE = 3;

        private static final String NAMED = "named";

        /** At the end of its name in safe mode. The page of a run looks for that. */
        private static final String SAFE = ", safe";

        /** A place closer than so many inches is where it is. And at full speed it needs less than so many to become slow. */
        private static final double NEXT = 1.5, BRAKES = 25;

        /** A robot that is slower than so many inches per second stops by itself. */
        private static final double MOVES = 3;

        /** Another robot that moves out of the way by itself gets so many seconds for that. */
        private static final double YIELDS = 0.4;

        /**
         * When it is slower than so many in/s, it can turn on the spot to look around. Then it looks for so many seconds, and so many more for
         * each radian that it has to turn. It needs so many inches of room around it. When it is that close to where it wants to face, in radians,
         * it sees what it can see from there.
         */
        private static final double SLOW_ENOUGH = 15, LOOKS_FOR = 0.7, LOOKS_LONGER = 0.4, TURNING = 0.5, LOOKS_THERE = 0.06;

        /**
         * No robot may hold another one in its place for 3 seconds. It does until one of them is 24 inches away from there (in BIOBUZZ, rule G421).
         * So when it has pushed for so many seconds, it goes around. If it is held up again before it is so many inches away, it only pushes for
         * so many seconds. Then it goes back.
         */
        private static final double LETS_GO = 1.8, FURTHER = 24, ONCE_MORE = 0.4;

        /** When it gets nowhere so close to something that stands on the field, it is that which is in the way, and not a robot. */
        private static final double AT_IT = 6;

        private final double sizeX = length > 0 ? length : LARGEST, sizeY = width > 0 ? width : LARGEST;
        private Pose goal;
        private double lookedAt, stoodAt;
        private boolean waits;
        private List<Obstacle> named; // what the team wanted it to avoid when it looked for its way
        private Style style = Style.USUAL;
        private String is = "find way"; // what the log and the dashboard call it, without its style
        private Object[] there = {};
        private Lookout lookout; // or null if it doesn't look out for other robots
        private double heldUpSince;
        private Path ahead; // it has turned to look where this path goes on, or null
        private double aheadFrom, looksTo, looksUntil, looksAgain; // from so many inches on, facing there, until then, and not again before that
        private Pose pushedAt; // where it began to push somebody, or null
        private double pushedTo; // and in which direction
        private double pushed, ranAt; // for so many seconds, and when it asked last
        private boolean letGo;

        FindWay(Supplier<Pose> target) {
            super(target);
        }

        private FindWay there(Object... numbers) {
            there = numbers;
            Object[] all = Arrays.copyOf(there, there.length + 1);
            all[there.length] = style;
            if (there.length > 0) doing(all);
            return this;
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
            named(is + SAFE);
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
            named(is + ", aggressive");
            return there(there);
        }

        @Override
        boolean goes(Pose there) {
            goal = there;
            waits = false;
            met = Collections.emptyList();
            heldUpSince = looksAt = Double.NaN;
            ahead = null;
            looksAgain = 0;
            pushedAt = null;
            letGo = false;
            ranAt = clock.seconds();
            lookout = style == Style.SAFE ? new Lookout(sizeX, sizeY, traffic.floor()) : null;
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
            if (findsPast(known.with(lookout), because) || finds(known.with(lookout), because)) return true;
            Pose here = pose();
            if (!known.isNextTo(here, goal)) return false;
            // It is right next to its goal, but another robot stands there. So it waits until that is gone.
            looksAt = clock.seconds();
            follower.hold(here, looksAt);
            return true;
        }

        /** Finds a way past the other robots, or returns false if there are none, or no way. */
        private boolean findsPast(WayFinder known, String because) {
            List<Obstacle> others = lookout.around(traffic.others(), pose().x, pose().y, velocity().speed(), clock.seconds());
            return !others.isEmpty() && finds(known.besides(others), because);
        }

        private boolean finds(WayFinder finder, String because) {
            Pose here = pose();
            Twist moves = velocity();
            double battery = volts;
            // Right next to its goal it goes straight there, unless somebody stands so close that it has to be careful.
            boolean careful = lookout != null && here.distanceTo(goal) > NEXT && !lookout.isFree(goal, traffic.others());
            Path way = worksOut(() -> !careful && finder.isNextTo(here, goal) ? null : finder.find(here, moves, goal, model, tuning, battery));
            lookedAt = clock.seconds();
            if (way != null) follower.follow(way, lookedAt, volts);
            else if (!careful && finder.isNextTo(here, goal)) follower.hold(goal, lookedAt);
            else return false;
            if (style == Style.AGGRESSIVE) follower.pushesFor(2 * LETS_GO); // it lets go before that, see pushesTooLong
            if (because != null) {
                newWays++;
                whyNewWay = because;
            }
            return true;
        }

        /**
         * Works out a way, and how fast the robot can go on it. That takes a hub a few loops, and many of them the first time after the robot
         * has been switched on. A robot that is on its way goes on meanwhile. One that a driver has moved until now brakes.
         */
        private Path worksOut(Supplier<Path> way) {
            double battery = volts;
            brakes = follower.mode() == PathFollower.Mode.IDLE && Math.hypot(velocity().vx, velocity().vy) > MOVES;
            Path found = scheduler().workOut(() -> {
                Path its = way.get();
                if (its != null) follower.getReady(its, battery);
                return its;
            });
            brakes = false;
            return found;
        }

        @Override
        protected void run() {
            scheduler().takeTurn();
            double now = clock.seconds();
            boolean tooLong = style == Style.AGGRESSIVE && pushesTooLong(now);
            if (!follower.isDone()) stoodAt = now;
            if (ahead != null) looksAhead(now);
            if (looksAt > 0) looksAtIt(now);
            if (ahead == null && !(looksAt > 0) && lookout != null && !waits && follower.mode() == PathFollower.Mode.PATH) looksOut(now);
            if (ahead != null || looksAt > 0 || now - lookedAt < AGAIN) return;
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
                if (tooLong) letsGo();
                else if (follower.getsNowhere() && (style != Style.AGGRESSIVE || isAtSomething())) goesAround();
                else if (Math.abs(follower.positionError()) > LOST) finds("far off");
                else if (named != avoided) staysAway();
            } else if (lookout != null && follower.mode() == PathFollower.Mode.HOLD && pose().distanceTo(goal) > LOST) {
                finds("pushed away");
            }
        }

        @Override
        protected boolean isDone() {
            return !waits && ahead == null && !(looksAt > 0) && super.isDone();
        }

        @Override
        protected void end(boolean interrupted) {
            super.end(interrupted);
            met = Collections.emptyList();
            looksAt = Double.NaN;
        }

        /** Something stands in its way that is not on the map. So it looks for a way around that. If there is none, that may go away. */
        private boolean goesAround() {
            if (met.size() == MOST) return false;
            Vec2 it = inFront(0), middle = inFront(THICK / 2);
            met = new ArrayList<>(met);
            met.add(Obstacle.circle("something in the way", middle.x, middle.y, THICK / 2));
            return finds(it.toString());
        }

        /** The place so many inches in front of the robot, the way it has to go on. */
        private Vec2 inFront(double inches) {
            Pose here = pose();
            double way = follower.wayOn(), c = Math.abs(Math.cos(way - here.heading)), s = Math.abs(Math.sin(way - here.heading));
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
            double back = pushedTo + Math.PI;
            Pose here = pose(), free = here;
            if (!letGo && goesAround()) {
                letGo = true;
                pushed = LETS_GO - ONCE_MORE;
                return;
            }
            for (int i = 2; i <= FURTHER + 2; i += 2) {
                Pose there = new Pose(here.x + i * Math.cos(back), here.y + i * Math.sin(back), here.heading);
                if (Math.max(Math.abs(there.x), Math.abs(there.y)) > Game.FIELD_WALL - Math.hypot(sizeX, sizeY) / 2) break;
                boolean touches = false;
                for (Obstacle o : obstacles) touches |= o.touches(there, sizeX, sizeY, 0);
                if (touches) break;
                free = there;
            }
            follower.hold(free, clock.seconds());
            noWay = true;
            foundNone();
            refuses();
        }

        /** Stops in front of another robot, and goes on when that is gone. If it doesn't go away by itself, this one goes around it. */
        private void looksOut(double now) {
            double from = follower.distanceAlongPath();
            double free = lookout.free(follower.path(), from, follower::comes, traffic.others(), now);
            follower.stopsAt(free);
            Pose here = pose();
            double unknown = lookout.seen(follower.path(), from, here, now), tight = lookout.tight();
            if (tight < unknown || tight < from + BRAKES) follower.slowsAt(tight, Lookout.GENTLY);
            else follower.slowsAt(unknown, lookout.slowly());
            if (now > looksAgain && velocity().speed() < SLOW_ENOUGH && lookout.isBlind() && looksFirst(from, here, now)) return;
            if (free == Double.MAX_VALUE) heldUpSince = Double.NaN;
            else if (Double.isNaN(heldUpSince)) heldUpSince = now;
            boolean mayGo = lookout.itMoves() && now - heldUpSince < YIELDS;
            if (free == Double.MAX_VALUE || mayGo || now - lookedAt < AGAIN) return;
            WayFinder known = met.isEmpty() ? wayFinder() : wayFinder().besides(met);
            boolean past = findsPast(known.with(lookout), "another robot");
            lookedAt = now;
            double turn = past || velocity().speed() > MOVES ? 0 : lookout.turnsToLook(here, this::hasRoomToTurn);
            if (turn != 0) {
                follower.hold(turned(here.heading + turn), now);
                looksAt = now;
            }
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

        /** Whether the robot can turn so far on the spot without touching anything. */
        private boolean hasRoomToTurn(double turn) {
            Pose there = turned(pose().heading + turn);
            for (Obstacle o : obstacles) if (o.touches(there, sizeX, sizeY, TURNING)) return false;
            for (Obstacle o : avoided) if (o.touches(there, sizeX, sizeY, TURNING)) return false;
            return lookout.isFree(there, traffic.others());
        }

        /** While it has turned to look at another robot, it asks again and again whether it can go on. */
        private void looksAtIt(double now) {
            if (now - lookedAt < AGAIN) return;
            WayFinder known = met.isEmpty() ? wayFinder() : wayFinder().besides(met);
            boolean past = findsPast(known.with(lookout), "another robot");
            if (!past && lookout.isFreeGoal(goal, traffic.others())) past = finds(known.with(lookout), "another robot");
            if (past) looksAt = Double.NaN;
            lookedAt = now;
        }

        /**
         * The team has named other things since it set out. If one of them stands in its way, it looks for another way. If there is none, it
         * goes on as far as it can.
         */
        private void staysAway() {
            named = avoided;
            Path way = follower.path();
            double from = follower.distanceAlongPath();
            if (freeUpTo(way, from, 0) == way.length() || finds(NAMED)) return;
            waits = true;
            double to = freeUpTo(way, from, BEFORE), end = 0;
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
            double k = slow.get().getAsDouble(), f = out(forward), l = out(left), t = shape(out(turn));
            Vec2 point = aim == null ? null : aim.get().get();
            scheduler().takeTurn();
            if (isNumber(k, "The number in speed(...)")) share = k;
            k = share;
            t *= k;
            if (point != null && !isNumber(point.x + point.y, "The point in aimAt(...)")) point = null;
            double far = Math.hypot(f, l);
            double fast = far > 0 ? k * shape(far) / far : 0; // how far the stick is out makes the speed, whichever way it points
            f *= fast;
            l *= fast;
            if (waiting) {
                if (f == 0 && l == 0 && t == 0 && point == null) return;
                takeOver();
            }
            Pose p = pose();
            boolean blind = isBlind();
            double facing = blind ? spare.heading() : p.heading;
            headingLost = fieldCentric && Double.isNaN(facing);
            boolean onField = fieldCentric && !headingLost;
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
        double facing = estimator.pose().heading;
        for (int i = 0; i < cameras.size(); i++) {
            int before = sightings.size();
            cameras.get(i).collect(map, sightings);
            if (!useCameras || needsCalibration(cameras.get(i))) continue;
            for (int k = before; k < sightings.size(); k++) {
                if (!estimator.see(sightings.get(k))) continue;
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
        double most = tuning.hardestPush(), ahead = (p[0] + p[1] + p[2] + p[3]) / 4, left = (p[1] + p[2] - p[0] - p[3]) / 4;
        double f = MotorDriver.gently(ahead, now.vx, model.kSx, model.kVx, model.kAx * most) - ahead;
        double l = MotorDriver.gently(left, now.vy, model.kSy, model.kVy, model.kAy * most) - left;
        double bx = model.kVx * now.vx, by = model.kVy * now.vy, bw = model.kVw * now.omega;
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

    /** How many tags the cameras saw in their last pictures. */
    public int tagsInView() {
        return inView;
    }

    /** Through a lens that nobody knows, everything looks too near or too far. The calibration finds out by how much. */
    private static boolean needsCalibration(TagCamera camera) {
        return !camera.knowsLens() && camera.mount().stretch == 0;
    }

    /** Which camera cannot be used before it has been calibrated, in words, or null. */
    String cameraToCalibrate() {
        for (int i = 0; i < cameras.size(); i++) {
            if (!needsCalibration(cameras.get(i))) continue;
            return "The FTC SDK does not know the lens of \"" + cameras.get(i).name() + "\", so the robot cannot use this"
                    + " camera yet. Run \"Lodestar 4: Calibrate Camera\" once.";
        }
        return null;
    }

    /** What the tags or the walls say is set up wrong about a camera, in words, or null when all is well. */
    public String cameraProblem() {
        for (int i = 0; i < cameras.size(); i++) {
            CameraReport report = estimator.report(cameras.get(i).mount());
            String problem = report == null ? null : report.problem();
            RobotWatcher floor = problem == null ? cameras.get(i).robots() : null;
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
