package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.ftc.LodestarAuto;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.season.Hives;
import java.util.function.DoubleSupplier;
import java.util.function.IntSupplier;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.HiveWatch;
import org.firstinspires.ftc.teamcode.Robot;

/**
 * Launches the 4 preloaded POLLEN, collects the 4 in the GARDEN corner, launches those, and parks.
 *
 * <p>The first 4 should tip the HIVE. The opening on that side is then down, so the robot goes around and
 * launches the next 4 into the opening on the other side, which is up by then.
 *
 * <p>With a camera that sees the HIVE, it checks that. If the HIVE has not tipped, it launches the next 4 into the first opening again.
 * Without a camera, or with one that doesn't see the HIVE, it always goes around.
 *
 * <p>Load all 4 balls behind the closed stop, none onto the pusher.
 *
 * <p>Start on the side where your HIVE begins with its opening up: audience side for RED, far side for BLUE. Put the back
 * of the robot against the wall, facing the HIVE.
 *
 * <p>At a place where it has never run, press Y on the first gamepad during INIT. Then it does the same driving, and no mechanism moves.
 *
 * <p>{@link OtherSideAuto} does the same from the other wall, and {@link PartnerAuto} works together with a partner that
 * does this one.
 *
 * <p>Every place is written for RED and turned around for BLUE.
 */
public abstract class CornerAuto extends LodestarAuto {

    @Autonomous(name = "CORNER RED", group = "Corner", preselectTeleOp = "Drive RED")
    public static class Red extends CornerAuto {
        public Red() {
            super(Alliance.RED);
        }
    }

    @Autonomous(name = "CORNER BLUE", group = "Corner", preselectTeleOp = "Drive BLUE")
    public static class Blue extends CornerAuto {
        public Blue() {
            super(Alliance.BLUE);
        }
    }

    // ---- Numbers to check on your robot ---------------------------------------------------------------------------

    /** True if balls leave over the BACK of the robot, or are taken in at the back. */
    private static final boolean LAUNCHER_AT_BACK = false, INTAKE_AT_BACK = false;
    /**
     * True: drives along the audience wall, head-on into the end of the line of balls, until it touches the wall in the
     * corner. False: faces the audience wall and meets all the balls at once.
     */
    private static final boolean HEAD_ON = true;
    /** Inches between the robot's side and the wall it drives along when it takes the balls. */
    private static final double WALL_GAP = 0.75;
    /** 0.1 to 1. Lower is gentler. Raise it once the driving looks good. */
    private static final double GRIP = 0.75;
    /** The last drive goes as fast as the robot can: being in time matters more than stopping exactly. */
    private static final double PARK_GRIP = 1;
    /** Inches per second along the line of balls, and for the last few inches up to the wall. */
    private static final double COLLECT_SPEED = 14, TOUCH_SPEED = 8;
    /** Then it pushes lightly against the wall for this many seconds, so that the last ball gets in. The intake stops after it:
     * longer pushes the balls off center. 0 to 1 is the push. */
    private static final double PRESS_TIME = 1.3, PRESS = 0.4;
    /** The intake starts this many inches before the corner, just before the robot reaches the first ball. */
    private static final double INTAKE_FROM = 30;
    /** If a drive takes longer than this, or the robot stands still for this long on the way, something is in the way. */
    private static final double GIVE_UP_AFTER = 6, BLOCKED_AFTER = 0.4;
    /** When it finds its own way, it stays 3 inches further away from the HIVE's frame than it has to. */
    protected static final Obstacle FRAME = Obstacle.box("room around the HIVE frame", -22.5, -27.8, 22.5, 27.8);
    /** Farther than this from where a path begins, the robot first finds its way there, around the HIVE's frame. */
    private static final double OFF_START = 10;
    /** The robot starts to drive when the flywheel reaches this speed. Both together pull the battery down. */
    private static final double DRIVE_FROM_RPM = 2000;

    /** Seconds after START when it stops launching and goes to park. */
    private static final double PARK_AT = 26;
    /** Wherever it is at this time, for example because something held it up: it drops everything and parks. */
    private static final double DROP_ALL_AT = 26.2;
    /** With balls left after the HIVE has tipped, it only goes around before this time, and launches there until a little later than usual. */
    private static final double REST_UNTIL = 20.8, LATE_PARK_AT = 26.8, LATE_DROP_ALL_AT = 27;
    /** After this many seconds, or so many more if it is late anyway, there is no time for another push before parking. */
    private static final double PUSH_UNTIL = 24, LATE_PUSH_UNTIL = 25;
    /**
     * On 2026-12-31 a ball turned the robot by more than a degree at the wall, and then none of the balls were in. When it stands so many degrees
     * off after pressing, it backs out by so many inches and goes in once more, if that begins before this time.
     */
    private static final double KNOCKED = 0.8, BACKS_OUT = 9, AGAIN_UNTIL = 14.5;
    /** After the first 4, it only pushes once more and waits for the HIVE before this time. Later, the corner balls need the time. */
    private static final double SPARE_UNTIL = 10;
    /** At most this long it waits to see the HIVE tip after the last push. */
    private static final double LOOK_FOR = 1.5;
    /** The same when it launches from the first place again: from there, the way to the LOADING ZONE is longer. */
    private static final double PARK_EARLY_AT = 24.5;
    /** It only goes over to the other opening before this time. Later, it would not launch anything there. */
    private static final double SWITCH_UNTIL = 18.5;
    /**
     * False: the camera only looks at the HIVE, and the robot drives by the Pinpoint alone, as in the run that went perfectly. Only change it
     * once "Drive RED" shows no problem with the camera: a wrong tilt in Robot.java would move the launching place by inches.
     */
    private static final boolean CAMERA_CORRECTS_PLACE = false;

    // ---------------------------------------------------------------------------------------------------------------

    private static final double WALL = 70.6, OPENING_X = 16.46, OPENING_Y = -12.75;
    /** The second seam between the tiles, counted from the middle of the field. */
    private static final double SECOND_SEAM = 47.1;

    protected final Alliance alliance;
    private final boolean otherSide;
    /** Chosen during INIT: nothing but the wheels moves. */
    private boolean driveOnly;
    protected final Robot robot = use(new Robot());
    /** Whether the HIVE has tipped, as the camera sees it. */
    protected final HiveWatch hive;
    /** The camera saw that the first 4 did not tip the HIVE. */
    private boolean notTipped;
    private boolean firstSetDone;
    /** In the second set, the robot looks at the HIVE after each ball. */
    private boolean watching;
    /** It takes the balls that are left to the other opening. */
    private boolean isLate;
    private int left = 4;

    protected CornerAuto(Alliance alliance) {
        this(alliance, false);
    }

    /** @param otherSide true to start at the wall where the HIVE's opening is down, and drive around to the one that is up */
    protected CornerAuto(Alliance alliance, boolean otherSide) {
        this.alliance = alliance;
        this.otherSide = otherSide;
        hive = new HiveWatch(robot, alliance);
    }

    /** The start of CORNER for red, also used by {@link StartSpot}. */
    static Pose start(double length) {
        return Pose.of(WALL - length / 2, OPENING_Y, LAUNCHER_AT_BACK ? 0 : 180);
    }

    /** The start for red at the far wall. The robot's right side is on the seam between two tiles, which is easy to hit. */
    protected final Pose otherStart() {
        return Pose.of(-WALL + robot.length() / 2, -SECOND_SEAM + robot.width() / 2, 0);
    }

    @Override
    protected Pose startPose() {
        return alliance.pose(otherSide ? otherStart() : start(robot.length()));
    }

    /** Where it launches into the opening on the other side: far side for RED. */
    protected final Pose secondSpot() {
        return Pose.of(-OPENING_X - Robot.LAUNCH_FROM, OPENING_Y, LAUNCHER_AT_BACK ? 180 : 0);
    }

    @Override
    protected Command plan() {
        robot.drive.useCameras(CAMERA_CORRECTS_PLACE);
        robot.drive.avoid(FRAME);
        robot.looksAfterEach = () -> watching;
        robot.holdsBalls = () -> watching && hive.seemsToTip();
        robot.mayPushAgain = () -> firstSetDone ? secondsSinceStart() < (isLate ? LATE_PUSH_UNTIL : PUSH_UNTIL) : secondsSinceStart() < SPARE_UNTIL && !hive.hasTipped();
        robot.readyToCollect();

        Command[] route = route();
        // It keeps turning in between, which takes much less power than starting again.
        Command scoring = route[0].with(robot.getReady(() -> Robot.LAUNCH_FROM).onlyIf(() -> !driveOnly));
        return sequence(scoring, route[1]);
    }

    /** Everything while the flywheel turns, and everything after it. */
    protected Command[] route() {
        double launching = LAUNCHER_AT_BACK ? 180 : 0, launchX = OPENING_X + Robot.LAUNCH_FROM;

        Pose first = Pose.of(launchX, OPENING_Y, 180 + launching);
        Pose second = secondSpot();
        Pose park = Pose.of(-35, -60, launching); // the middle of the LOADING ZONE, 3 inches from the wall

        Path toFirst = alliance.path(otherSide ? aroundTheHive(first)
                : Path.from(start(robot.length())).gentle(GRIP).lineTo(first).build());
        Path toCorner = alliance.path(HEAD_ON ? headOn(first) : sideOn(first));
        // Backs out of the corner first, then goes between the HIVE's frame and the FLOWER at the wall.
        Path toSecond = alliance.path(Path.from(corner()).gentle(GRIP)
                .lineTo(corner().x - 9, corner().y + 9).keepHeading()
                .curveTo(46, -44, 24, -44).turnTo(launching)
                .lineTo(-24, -44).keepHeading()
                .curveTo(-launchX, -44, -launchX, OPENING_Y).keepHeading()
                .build());
        Path toPark = alliance.path(Path.from(second).gentle(PARK_GRIP).lineTo(park).build());
        // Back to the first place, for when the HIVE has not tipped.
        Path backToFirst = alliance.path(Path.from(corner()).gentle(GRIP)
                .lineTo(corner().x - 4, corner().y + 9).keepHeading()
                .curveTo(first.x, -38, first.x, first.y).turnTo(180 + launching)
                .build());

        Command scoring = sequence(
                flywheelFirst(),
                // 1. The 4 it starts with. They should tip the HIVE.
                go(toFirst, first),
                launchPreloads(first),
                lookAtHive(),
                // 2. The 4 in the corner.
                collect(intoCorner(toCorner).then(press()).then(onceMore())),
                // 3. Around the HIVE, to the opening that is up now. Or back to the first one, if the camera saw that it is still up.
                either(() -> notTipped,
                        sequence(goHolding(backToFirst, first), launchSecond(first, second)),
                        sequence(goHolding(toSecond, second), launchSecond(second, first))));
        return new Command[] {scoring.until(() -> secondsSinceStart() > (isLate ? LATE_DROP_ALL_AT : DROP_ALL_AT)).then(robot::readyToCollect),
                // 4. Park in the LOADING ZONE.
                either(() -> robot.pose().distanceTo(alliance.pose(second)) > 12, goFreely(park), go(toPark, park))};
    }

    /** A drive to a place, both for red. {@link AnywhereAuto} finds its own way there. */
    protected Command go(Path usual, Pose place) {
        return drive(usual);
    }

    /** The same, with balls in the robot. */
    private Command goHolding(Path usual, Pose place) {
        return go(usual, place).with(robot.holdBalls().onlyIf(() -> !driveOnly));
    }

    /** Goes into the corner a second time if it was knocked aside there. */
    private Command onceMore() {
        if (!HEAD_ON) return waitSeconds(0);
        Pose in = corner(), out = Pose.of(in.x, in.y + BACKS_OUT, Math.toDegrees(in.heading));
        Path back = alliance.path(Path.from(in).lineTo(out).keepHeading().build());
        Path again = alliance.path(Path.from(out).lineTo(in.x, in.y + 3).keepHeading().maxSpeed(COLLECT_SPEED)
                .lineTo(in.x, in.y - 2).keepHeading().maxSpeed(TOUCH_SPEED).build());
        double facing = alliance.pose(in).heading;
        return sequence(drive(back), intoCorner(again), press()).onlyIf(() -> secondsSinceStart() < AGAIN_UNTIL
                && Math.abs(Math.toDegrees(Angles.wrap(robot.pose().heading - facing))) > KNOCKED);
    }

    /** A way from anywhere that the robot finds itself, for red. */
    protected Command goFreely(Pose place) {
        return findWay(place);
    }

    /** Right after the first launch. Without a camera that sees the HIVE, this takes no time and changes nothing. */
    private Command lookAtHive() {
        return waitUntil(() -> !hive.seesNotTipped()).timeout(LOOK_FOR).onlyIf(() -> !driveOnly && secondsSinceStart() < SPARE_UNTIL + LOOK_FOR)
                .then(() -> notTipped = !driveOnly && hive.seesNotTipped());
    }

    /** Launches the 4 from the corner here. If the camera sees that this opening is down, it goes to the other one, or keeps them if it is late. */
    private Command launchSecond(Pose here, Pose other) {
        return sequence(
                // It saw the HIVE from the first place before. If it doesn't see it up from there again, it has tipped meanwhile.
                waitUntil(() -> !hive.isTrusted() || (isFirst(here) ? hive.standsUp() : hive.seesIt())).timeout(isFirst(here) ? 0.7 : 0.4),
                either(() -> !driveOnly && isDownAt(here) || isFirst(here) && hive.isTrusted() && !hive.standsUp(),
                        sequence(goFreely(other), launchFour(other)).onlyIf(() -> secondsSinceStart() < SWITCH_UNTIL),
                        launchFour(here).then(takeTheRest(other).onlyIf(() -> isFirst(here) && hive.hasTipped()))));
    }

    /** The HIVE has tipped before all 4 were gone: launches the others at the other opening. When it is too late for that, it keeps them. */
    private Command takeTheRest(Pose other) {
        return sequence(
                run(() -> {
                    left = 4 - robot.gone();
                    isLate = true;
                }),
                goFreely(other),
                launchFour(other, () -> left)).onlyIf(() -> robot.gone() < 4 && secondsSinceStart() < REST_UNTIL);
    }

    /**
     * The 4 from the corner. At the first opening it looks at the HIVE after each ball. When that seems to tip, no more balls go. If it swings
     * back, they go on. If it has tipped, the robot takes the ones that are left to the other opening, or keeps them if it is late.
     */
    private Command launchFour(Pose from) {
        return launchFour(from, () -> 4);
    }

    private Command launchFour(Pose from, IntSupplier howMany) {
        Command four = launch(from, robot.launchSet(howMany, 1));
        // At the first opening it has to stop as soon as the HIVE tips: that opening is down then.
        if (isFirst(from)) {
            four = run(() -> watching = hive.standsUp())
                    .then(four.until(() -> hive.hasTipped() || watching && hive.isGone() || secondsSinceStart() > PARK_EARLY_AT))
                    .then(() -> {
                        if (watching && hive.isGone()) hive.hasGone();
                        watching = false;
                    });
        }
        return four.then(robot::readyToCollect);
    }

    /** The first launching place is at the opening that is up at the start. */
    private static boolean isFirst(Pose place) {
        return place.x > 0;
    }

    /** The camera sees right now that the opening at this place is down. */
    private boolean isDownAt(Pose place) {
        return hive.seesIt() && hive.hasTipped() == isFirst(place);
    }

    /** Drives to a place for red, on a way that the robot finds itself. */
    private Command findWay(Pose red) {
        return robot.drive.findWayTo(alliance.pose(red)).timeout(GIVE_UP_AFTER);
    }

    @Override
    protected void beforeStart(Telemetry telemetry) {
        hive.look();
        telemetry.addData("CAMERA", hive.tilt());
        if (gamepad1 != null && gamepad1.yWasPressed()) driveOnly = !driveOnly;
        telemetry.addLine(driveOnly ? "ONLY DRIVES: no launching, no collecting. Y: do everything" : "Does everything. Y: only drive, to try the way out");
    }

    @Override
    protected void everyLoop() {
        hive.look();
        // Driver control goes on with this, also if the tilt in Robot.java is not right yet.
        if (hive.isTrusted()) Hives.of(robot).leans(alliance, hive.hasTipped() != (alliance == Alliance.RED));
    }

    /** The flywheel first, while the robot stands still. */
    protected final Command flywheelFirst() {
        return waitUntil(() -> driveOnly || robot.launcher.rpm() > DRIVE_FROM_RPM || robot.launcherStuck()).timeout(5);
    }

    /** Where the robot stands when it has all the balls. */
    private Pose corner() {
        double side = robot.width() / 2 + WALL_GAP, front = robot.length() / 2;
        return HEAD_ON ? Pose.of(WALL - side, -WALL + front, INTAKE_AT_BACK ? 90 : -90)
                : Pose.of(WALL - front - 0.5, -WALL + side, INTAKE_AT_BACK ? 180 : 0);
    }

    /** Turns away from the wall, moves next to it, and drives into the end of the line of balls until it touches the corner. */
    private Path headOn(Pose from) {
        Pose corner = corner();
        double heading = INTAKE_AT_BACK ? 90 : -90;
        // The line ends 47.4 inches from the field's center line. The robot is straight before its front gets there.
        double before = -47.4 + robot.length() / 2 + 2;
        return Path.from(from).gentle(GRIP)
                .curveTo(from.x, -22, from.x + 4, -28).turnTo(heading)
                .curveTo(corner.x, -33, corner.x, before).keepHeading()
                .lineTo(corner.x, corner.y + 3).keepHeading().maxSpeed(COLLECT_SPEED)
                .lineTo(corner.x, corner.y - 2).keepHeading().maxSpeed(TOUCH_SPEED) // 2 inches more, so that it pushes
                .build();
    }

    /** From the far wall, between the HIVE's frame and the FLOWER at the alliance's wall, to the opening that is up at first. */
    private Path aroundTheHive(Pose first) {
        Pose from = otherStart();
        return Path.from(from).gentle(GRIP)
                .curveTo(-44, from.y, -24, -44).keepHeading()
                .lineTo(20, -44).keepHeading()
                .curveTo(first.x, -44, first.x, first.y).turnTo(Math.toDegrees(first.heading))
                .build();
    }

    /** Turns on the way, then goes straight at the audience wall. */
    private Path sideOn(Pose from) {
        Pose corner = corner();
        return Path.from(from).gentle(GRIP)
                .curveTo(from.x, -48, corner.x - 14, corner.y).turnTo(INTAKE_AT_BACK ? 180 : 0)
                .lineTo(corner.x, corner.y).keepHeading().maxSpeed(COLLECT_SPEED)
                .build();
    }

    /** Parking is worth more than one more ball. */
    protected double stopLaunchingAt() {
        return PARK_AT;
    }

    private boolean timeToPark() {
        return secondsSinceStart() > (isLate ? LATE_PARK_AT : stopLaunchingAt());
    }

    protected final double secondsSinceStart() {
        return robot.secondsSinceStart();
    }

    /** The 4 it starts with, from this place. All of them wait behind the stop. No extra push once the camera has seen the HIVE tip. */
    protected final Command launchPreloads(Pose from) {
        return run(hive::mayTip).then(launch(from, robot.launchSet())).then(() -> firstSetDone = true);
    }

    /** A path for red, turned around for blue. */
    protected final Command driveFor(Path red) {
        return drive(alliance.path(red));
    }

    /** Follows the path. It also ends when the robot has stopped on the way, so it does not keep pushing. */
    private Command drive(Path path) {
        return drive(path, () -> BLOCKED_AFTER);
    }

    /** Before the wall, a ball can hold the robot up for a moment. It gets more time there. */
    private Command intoCorner(Path path) {
        Pose there = alliance.pose(corner());
        return drive(path, () -> robot.pose().distanceTo(there) < 1.5 ? 0.25 : 1);
    }

    /** Pushes forward lightly. */
    private Command press() {
        double forward = INTAKE_AT_BACK ? -PRESS : PRESS;
        return robot.drive.sticks(() -> forward, () -> 0, () -> 0).robotCentric().timeout(PRESS_TIME);
    }

    private Command drive(Path path, DoubleSupplier patience) {
        Command blocked = new Command() {
            private double stillSince;

            @Override
            protected void start() {
                stillSince = 0;
            }

            @Override
            protected void run() {
                if (robot.drive.velocity().speed() > 2) stillSince = elapsed();
            }

            @Override
            protected boolean isDone() {
                return elapsed() - stillSince > patience.getAsDouble();
            }
        };
        Command along = race(robot.drive.follow(path), blocked).timeout(GIVE_UP_AFTER);
        // If something held the robot up before, it may be somewhere else. The straight way to this path could lead through the HIVE's frame.
        Pose start = path.start();
        return either(() -> robot.pose().distanceTo(start) < OFF_START, along,
                robot.drive.findWayTo(start).timeout(GIVE_UP_AFTER).then(along.onlyIf(() -> robot.pose().distanceTo(start) < OFF_START)));
    }

    @Override
    protected void show(Telemetry telemetry) {
        telemetry.addData("FLYWHEEL", robot.speedReport());
        telemetry.addData("HIVE", hive.status());
        if (!driveOnly) telemetry.addData("RPM at the opening and the push", robot.pushedAt());
        if (robot.launcherStuck()) telemetry.addLine("FLYWHEEL STUCK OR TOO SLOW: its power is off. Look for a jam, a loose wire or a low battery.");
    }

    /** Waits until the robot stands still on the spot, and launches 4. It launches nothing if it never got there. */
    private Command launch(Pose from, Command launching) {
        Pose there = alliance.pose(from);
        return either(() -> driveOnly, waitSeconds(1.5), sequence(
                waitUntil(() -> robot.pose().distanceTo(there) < 0.75 && robot.drive.velocity().speed() < 2).timeout(1),
                waitSeconds(0.1),
                launching.until(this::timeToPark).onlyIf(() -> robot.pose().distanceTo(there) < 4),
                run(robot::readyToCollect)));
    }

    private Command collect(Command driving) {
        // Not earlier than needed: the intake presses the balls against the closed stop.
        Pose there = alliance.pose(corner());
        return driving.with(waitUntil(() -> robot.pose().distanceTo(there) < INTAKE_FROM && robot.pusher.restsAtA())
                .then(robot.intake.in()).onlyIf(() -> !driveOnly));
    }
}
