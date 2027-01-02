package io.github.rejatkrishnan.lodestar.season;

import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.Drive;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Commands;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.Roller;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.plan.SeenBall;
import io.github.rejatkrishnan.lodestar.plan.Traffic;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

/**
 * Driver control for BIOBUZZ in which the driver only picks up balls and presses a button. The robot then drives by itself to where it can launch
 * soonest, around everything that stands on the field, and launches. It goes to the opening of the HIVE that is up.
 *
 * <pre>{@code
 * Teleport teleport = new Teleport(robot, alliance);              // in bindings()
 * when(() -> gamepad1.x).onPress(teleport.safe());                // stops for other robots, or goes around them
 * when(() -> gamepad1.b).onPress(teleport.aggressive());          // full speed, and pushes them aside
 * when(() -> gamepad1.a).onPress(teleport.back());                // back to where the driver has pressed X or B
 * when(() -> gamepad1.left_trigger > 0.5).onPress(teleport.park());
 * when(() -> gamepad1.right_bumper).whileHeld(teleport.collect()); // drives over the balls that its webcam sees
 * }</pre>
 *
 * <p>Moving a stick ends all of that at once. A camera that looks up at the HIVE sees which opening is up. Without one, a driver tells the robot
 * with {@link #leftIsUp} and {@link #rightIsUp}.
 *
 * <p>It launches with the launcher and the intake from Robot.java, see {@link BiobuzzRobot}, and stands as far from the opening as the launcher's
 * nearest {@code .shot(inches, rpm)} says: right in front of it, or up to 30 degrees further around if it is there sooner, see
 * {@link Biobuzz#launchesAround}. A place of your own goes into Robot.java as {@code game(new Biobuzz().launchesFrom(x, y, heading))}, or a
 * driver shows it to the robot, see {@link #learnsThisPlace}. Then it launches exactly from there. How fast the launcher has to turn, drivers can
 * find out, too, see {@link #launchFaster}.
 */
public final class Teleport {
    /** Driver control takes so many seconds. The gamepad buzzes so many seconds before the last moment to drive home. */
    private static final double LASTS = 120, EARLIER = 3;

    /**
     * With more seconds left than this, nobody has to think of the end. After that, the robot works out every so often how long one of its ways
     * takes, one after the other.
     */
    private static final double LONG = 30, ASKS = 0.1;
    private static final int WAYS = 3;

    /** If it finishes the match by itself, it plans so many seconds to spare. */
    private static final double SPARE = 1;

    /**
     * A way takes about so many times as long as planned: one for a robot that looks out for others and stops to do so, and one for the rest. Each
     * trip that was planned to take more than a second tells it more, and counts as much as this share. But whoever is held up for much longer than
     * usual only counts as if it had been so many times as long.
     */
    private static final double CAREFUL = 1.35, CARELESS = 1.1, LEARNS = 0.3, MUCH_LONGER = 2.5;

    /** A robot that is on its way already is there so many seconds sooner than one that still has to set out. */
    private static final double ROLLS = 0.4;

    /**
     * To fetch one more ball and be at its launch place with that, it drives so many inches per second on average, and needs so many seconds more.
     * If it knows of no ball, it would probably have to drive so many inches for one.
     */
    private static final double FETCHES = 40, ONE_MORE = 1.2, ANYWHERE = 100;

    /** So many balls that go in bring as many points as parking. */
    private static final int PARKING = 3;

    /** Once it is at its launch place, it takes so many seconds until the first ball goes into the launcher, unless it has found that out. */
    private static final double SETTLES = 0.5;

    /** The robot is there if it is no more than so many inches away. */
    private static final double THERE = 3;

    /** While somebody is in the way, it looks every so many seconds for a place that is free. It keeps so many inches away from others. */
    private static final double LOOKS = 0.5, ROOM = 2.5;

    /**
     * If somebody stands where it wants to go and can't be pushed away, it tries so many other places. It has only run into that one, so it
     * doesn't know exactly where that is. So a place with so many inches of room is worth a try, too.
     */
    private static final int ELSEWHERE = 2;
    private static final double MAY_FIT = 1;

    /** A button that changes something for good has to be held for so many seconds. */
    private static final double HELD = 1;

    /** Whoever makes the launcher faster or slower changes it by so many RPM each time. */
    private static final double STEP = 50;

    /** A robot may have so many balls (rule G407). It launches as often as that if nothing counts them. */
    private static final int MOST = 4;

    /** Once the last ball is at the front of the robot, the intake needs so many more seconds to pull it in, unless a sensor says that it is in. */
    private static final double PULLS = 0.3;

    /**
     * What the intake does once the robot is full. After so many seconds, even a heavy one hardly turns any more, so a ball that a sensor sees from
     * then on is on its way out. Then it turns around for so many. If a sensor has seen one ball too many, it does that until so many seconds after
     * the sensor has seen that the last time instead, but no longer than so many. Taking one in again takes no longer than that, either.
     */
    private static final double STOPS = 0.3, BACK = 0.3, IS_OUT = 0.1, LONGEST = 0.6;

    /** After that, it still watches its sensors for so many seconds, unless it launches the balls before that. */
    private static final double WATCHES = 1;

    /** The ball lies right in front of the intake then, and may get in again. So it tries that so many times. */
    private static final int TRIES = 3;

    /** After a button of the team's own has pushed balls into the launcher for so many seconds, the robot has none any more. */
    private static final double LAUNCHES = 0.3;

    /** Whoever stops a launch after this share of its time has mostly seen the last ball fly. */
    private static final double NEARLY_ALL = 0.7;

    /** Before it has pushed for this share of the time that one ball takes, none has gone. */
    private static final double NONE_YET = 0.5;

    /** A driver who presses the button again within so many seconds knows better how many balls there are. */
    private static final double ASKS_AGAIN = 3;

    /** The middle of the LOADING ZONE along x, half its length, and where it ends along y. The robot reaches so many inches into it. */
    private static final double ZONE = -35.25, HALF_ZONE = 11.35, ZONE_ENDS = -59.1, INTO = 4;

    /** Two robots fit into the LOADING ZONE side by side. Each of them is so many inches away from its middle. */
    private static final double BESIDE = 10.5;

    /** A robot with plain wheels that is no further away from there than so many inches goes on to park where it was going to. */
    private static final double STILL_THERE = 12;

    /** If somebody stands right in the middle of it, there is still room at its ends. It is enough if so many inches of the robot are inside. */
    private static final double[] INSIDE = {4, 2};

    /**
     * With plain wheels, the robot turns about so many radians in a second. Where its camera doesn't look, each so many inches take a
     * second more.
     */
    private static final double TURNS = 4, BLIND = 43;

    /** As long and as wide as the rules allow, in inches. It counts on that if Robot.java doesn't say how large the robot is. */
    private static final double LARGEST = 18;

    private final LodestarRobot robot;
    private final Alliance alliance;
    private final BiobuzzRobot balls;
    private final Hives hives;
    private final LaunchPlaces places;
    private final List<Flywheel> launchers;
    private final List<Object> feeders; // the mechanisms that push balls into them
    private final List<Roller> rollers = new ArrayList<>(); // those that turn while it launches
    private final double length, width;
    private boolean launches;
    private final List<Object> intake; // what picks balls up
    private final boolean feedsLauncher; // it pushes them into the launcher as well, so it may not run while that turns
    private final boolean clears; // it can turn around, and somebody counts the balls
    private boolean keepsIntake; // a trip is only a step of something that also collects, so nobody else has the intake, but it doesn't run
    private int toClear; // the intake has just stopped, the robot may have so many balls, and one more might be half way in. Or 0
    private boolean isClearing; // it takes care of that now
    private double feedsSince = Double.NaN;
    private boolean isLaunching; // a trip does, and counts the balls that are gone
    private Pose launchesAt; // the place that a trip has chosen, or null
    private double each = Balls.EACH, settles = SETTLES; // it needs so many seconds to launch one ball, and before the first one
    private double wasFull = Double.NEGATIVE_INFINITY; // when it last said that it has enough balls
    private Pose cameFrom; // where the last trip began, or null
    private Pose parks; // where it has last parked, or wanted to, or null
    private boolean wasAggressive;
    private double endedAt = Double.NEGATIVE_INFINITY, askedAt = Double.NEGATIVE_INFINITY;
    private int asksFor; // one of the three ways: home, to the launch place, and home from there. Each of them takes so many seconds
    private final double[] takes = new double[WAYS];
    private double slower; // it takes so many times as long as planned
    private boolean finishes; // one of the buttons launches what is left before it parks
    private boolean seesTheClock; // the robot does that by itself, so nobody has to tell the driver
    private boolean isOver; // there is nothing left to do but that
    private boolean hasCollected; // the intake has run since the last launch
    private String says = "";
    private boolean blind; // it was to collect, but its webcam sent no pictures any more

    /** For most robots: Robot.java says what it does with the balls, see {@link BiobuzzRobot}. One without a launcher only drives. */
    public Teleport(LodestarRobot robot, Alliance alliance) {
        this(robot, alliance, Balls.ofAny(robot));
    }

    /** Make it after INIT, for example in {@code bindings()}. */
    public Teleport(LodestarRobot robot, Alliance alliance, BiobuzzRobot balls) {
        if (robot.drive == null) throw new IllegalStateException("Make the Teleport after INIT: in bindings(), or after robot.init(this).");
        this.robot = robot;
        this.alliance = alliance;
        this.balls = balls;
        hives = Hives.of(robot);
        places = new LaunchPlaces(robot, alliance, balls.launchFrom());
        length = robot.length() > 0 ? robot.length() : LARGEST;
        width = robot.width() > 0 ? robot.width() : LARGEST;
        slower = robot.robotWatchers().isEmpty() || robot.hasPlainWheels() ? CARELESS : CAREFUL; // those don't stop to look around
        launches = !(balls instanceof Balls.OnlyDrives);
        launchers = Balls.launchers(balls);
        feeders = Balls.feeders(balls);
        for (Object m : balls.launch(1).needs()) if (m instanceof Roller) rollers.add((Roller) m);
        intake = balls.collect().needs();
        feedsLauncher = Balls.brake(balls) != null;
        clears = Balls.giveBack(balls) != null && (robot.traffic().hasBallSensors() || balls.held() >= 0);
        BooleanSupplier collects = Balls.collects(robot, balls), givesBack = Balls.givesBack(balls);
        robot.traffic().takesBallsWhen(() -> (isClearing || !keepsIntake) && collects.getAsBoolean());
        robot.traffic().givesBallsBackWhen(givesBack);
        robot.scheduler().when(() -> !seesTheClock && (finishes ? isTimeToFinish() : isTimeToPark())).onPress(() -> robot.buzz(4));
        robot.scheduler().when(collects).onPress(() -> hasCollected = true);
        robot.scheduler().when(this::hasLaunched).onPress(this::emptied).onRelease(Commands.run(this::emptied));
        Command getsOut = Commands.waitSeconds(Balls.EACH).then(Commands.run(() -> robot.traffic().spatOut(1)));
        robot.scheduler().when(givesBack).whileHeld(getsOut.repeatedly().named("teleport, balls get out"));
        if (clears) robot.scheduler().when(this::isLeftToClear).onPress(new Clearing());
    }

    /** It drives to the launch place and gets the launcher ready, but the driver launches with another button. */
    public Teleport onlyDrives() {
        launches = false;
        return this;
    }

    // ---- Buttons -----------------------------------------------------------------------------------------------------

    /**
     * Drives to where it can launch soonest, and launches. It stops for other robots that a camera sees, or goes around them. If somebody stands on
     * its launch place, it takes one beside it. See {@link Drive.FindWay#safe}: without a camera that sees the floor, it only drives slowly.
     */
    public Command safe() {
        return new Trip(false, false);
    }

    /** The same at full speed, and it pushes other robots aside. See {@link Drive.FindWay#aggressive}. */
    public Command aggressive() {
        return new Trip(true, false);
    }

    /**
     * Picks up balls by itself for as long as the button is held: the robot drives over the ones that its webcam sees, until 4 are in it. Then the
     * gamepad buzzes for a moment.
     *
     * <pre>{@code when(() -> gamepad1.right_bumper).whileHeld(teleport.collect());}</pre>
     *
     * <p>Let go of the sticks before you press it. Whoever pushes one steers, and then only the intake runs, until the button is pressed anew.
     * Without a webcam that sees the floor, that is all that this ever does.
     *
     * <p>The robot takes POLLEN, and the NECTAR of its own alliance if {@link BiobuzzRobot#takesNectar} says so. How wide the intake is stands in
     * Robot.java: {@code intakeWidth(inches)}.
     */
    public Command collect() {
        robot.seenBalls(); // from now on, the cameras look for them
        return new Collecting(false, false);
    }

    /**
     * Picks up balls and launches them, again and again, for as long as the button is held. See {@link #collect} and {@link #safe}. It needs a webcam
     * that sees the floor. Pushing a stick ends it. When the match is nearly over, it launches what it has in time, and parks, see {@link #finish}.
     */
    public Command cycles() {
        robot.seenBalls(); // from now on, the cameras look for them
        Command trip = launches ? safe().until(this::isTooLate) : safe();
        Command once = new Collecting(clears, launches).then(whileItClears(trip).onlyIf(() -> !isOver && held() != 0)), all = once;
        if (launches) {
            Command rounds = once.repeatedly().until(() -> blind || isOver);
            all = goesByTheClock(rounds.then(finishes(() -> whileItClears(new Trip(false, true))).onlyIf(() -> isOver)));
        }
        return Commands.either(this::canCycle, all, Commands.nothing()).named("teleport, cycles");
    }

    private Command whileItClears(Command trip) {
        return clears ? trip.with(new Clearing()) : trip;
    }

    /**
     * Finishes the match: launches the balls that are in the robot, and parks in the LOADING ZONE. If the time is too short for both, it does what
     * brings more points, and it stops at 0:00. The gamepad buzzes four times when it is time to press this button, see {@link #isTimeToFinish}.
     *
     * <pre>{@code when(() -> gamepad1.left_trigger > 0.5).onPress(teleport.finish());}</pre>
     *
     * <p>If neither a sensor nor a webcam counts the balls, it launches if the intake has run since the last time.
     */
    public Command finish() {
        finishes = true;
        return goesByTheClock(finishes(() -> new Trip(false, true))).named("teleport, finish");
    }

    /** One more ball may get in just as the robot sets out for home. If there is time for that, it still launches that one. */
    private Command finishes(Supplier<Command> trip) {
        return launchesInTime(trip.get()).then(park().until(this::hasOneMore), launchesInTime(trip.get()).then(park()).onlyIf(this::hasOneMore));
    }

    /** On its way to the launch place, it turns around once it is too late for that. But what it has begun to launch, it launches. */
    private Command launchesInTime(Command trip) {
        return trip.until(this::isTooLate).onlyIf(() -> canStillLaunch(0) || isTooLateToPark());
    }

    /** Whether the robot, on its way home, has a ball after all, and time to launch it with something to spare. */
    private boolean hasOneMore() {
        return mayHold() > 0 && !isParked() && canStillLaunch(-SPARE);
    }

    /** Whether the robot, on its way to its launch place, had better go home instead. Then the match is over but for that. */
    private boolean isTooLate() {
        if (isLaunching || mayHold() == 0 || canStillLaunch(ROLLS) || isTooLateToPark()) return false;
        isOver = true;
        return true;
    }

    /** Whether the robot can't be home in time any more, but has balls. Then it launches as many of them as it still can. */
    private boolean isTooLateToPark() {
        return launches && mayHold() > 0 && endsSoon() && !isParked() && secondsLeft() < home();
    }

    private Command goesByTheClock(Command all) {
        return Commands.run(() -> {
            says = "";
            seesTheClock = secondsLeft() > 0;
        }).then(all.until(this::isAtTheEnd)).finallyDo(() -> seesTheClock = false);
    }

    /** The match is over, and a robot may not move by itself any more (rule G404). Whoever presses a button after that only practices. */
    private boolean isAtTheEnd() {
        if (!seesTheClock || secondsLeft() > 0) return false;
        says = "0:00, so the robot has stopped. If you only practice, press the button again to go on.";
        robot.longBuzz();
        return true;
    }

    /** Drives back to where the last trip began, to pick up the next balls. */
    public Command back() {
        return Commands.either(() -> cameFrom != null, drives(() -> cameFrom), Commands.run(() -> refuses("There was no trip yet to go back from.")))
                .named("teleport, back");
    }

    /**
     * Drives to the LOADING ZONE and parks: 5 points at the end of the match. If a webcam sees on the way that somebody else stands there already,
     * the robot goes to another place in it.
     */
    public Command park() {
        return new Parking();
    }

    /** Robots that see others are careful with them. The others would only be slow. */
    private Command drives(Supplier<Pose> to) {
        return Commands.either(() -> robot.robotWatchers().isEmpty() || wasAggressive, robot.drive.findWayTo(to), robot.drive.findWayTo(to).safe());
    }

    /**
     * Takes the place where the robot is now for its launch place, once a button has been held for a second. The robot knows it from then on,
     * also after it has been switched off, and works out the same place at the other opening and for the other alliance. It launches exactly from
     * there, unless another robot stands in the way or {@link Biobuzz#launchesAround} says something else.
     *
     * <pre>{@code when(() -> gamepad1.dpad_up).whileHeld(teleport.learnsThisPlace());}</pre>
     */
    public Command learnsThisPlace() {
        return Commands.sequence(Commands.waitSeconds(HELD), Commands.run(() -> {
            if (!knowsPlace()) return;
            places.learn();
            says = "Saved. The robot launches from here now, and from the same place at the other opening. In Robot.java, that is " + places.code();
            robot.buzz(2);
        })).named("save the launch place");
    }

    /**
     * Tells the robot where it is, once a button has been held for a second: in the corner of the field at the driver's left hand, its back
     * against the driver's wall and its left side against the other one. For practice without an autonomous before it.
     *
     * <pre>{@code when(() -> gamepad1.back).whileHeld(teleport.isInTheCorner());}</pre>
     */
    public Command isInTheCorner() {
        return Commands.sequence(Commands.waitSeconds(HELD), Commands.run(() -> {
            robot.drive.setPose(alliance.pose(-Biobuzz.WALL + width / 2, -Biobuzz.WALL + length / 2, 90));
            says = "The robot is in the corner at your left hand.";
            robot.buzz(2);
        })).named("in the corner");
    }

    /** The opening at the driver's left hand is up now. For a robot without a camera, or if the camera can't see the HIVE. */
    public void leftIsUp() {
        hives.leans(alliance, alliance != Alliance.RED);
    }

    /** The opening at the driver's right hand is up now. */
    public void rightIsUp() {
        hives.leans(alliance, alliance == Alliance.RED);
    }

    /**
     * The last balls fell short, so from now on the launcher turns 50 RPM faster for shots from there. The robot still knows that after it has
     * been switched off, until somebody changes the speed in Robot.java. So a team needs no {@code .shot(inches, rpm)} to begin with: the
     * launcher starts with a guess, and a driver presses this button or the other one until the balls go in.
     *
     * <pre>{@code when(() -> gamepad2.dpad_up).onPress(teleport::launchFaster);}</pre>
     */
    public void launchFaster() {
        corrects(STEP);
    }

    /** The last balls flew too far, so the launcher turns 50 RPM slower from now on. */
    public void launchSlower() {
        corrects(-STEP);
    }

    private void corrects(double rpm) {
        if (launchers.isEmpty()) refuses("Robot.java has no Flywheel with which this robot launches.");
        for (Flywheel each : launchers) {
            each.correct(rpm);
            robot.saveNumbers(each);
        }
    }

    // ---- To ask ------------------------------------------------------------------------------------------------------

    /**
     * Its launch place in front of the opening that is up now. If the robot is somewhere else around the opening sooner, it may launch from there,
     * see {@link Biobuzz#launchesAround}.
     */
    public Pose launchPlace() {
        return places.usual(hives.audienceIsOpen(alliance));
    }

    /** The middle of the opening that is up, to aim at. */
    public Vec2 opening() {
        return hives.opening(alliance);
    }

    /** Seconds until the match ends, counted from START. The clock on the field is the one that counts. */
    public double secondsLeft() {
        return Math.max(0, LASTS - robot.secondsSinceStart());
    }

    /** True once the robot should drive home to park in time. The gamepad buzzes then, unless one of the buttons does {@link #finish}. */
    public boolean isTimeToPark() {
        return endsSoon() && !isParked() && secondsLeft() < home() + EARLIER;
    }

    /** True once it is time for {@link #finish}: to launch the balls that are in the robot, and to park after that. The gamepad buzzes then. */
    public boolean isTimeToFinish() {
        return hasToGo(EARLIER) && (!isParked() || canStillLaunch(0));
    }

    /** Whether no more than so many seconds are left to spare. */
    private boolean hasToGo(double spare) {
        return endsSoon() && secondsLeft() < spare + (canStillLaunch(0) ? toLaunch() + toHome() : home());
    }

    /** Whether the robot has no balls, and no time to get one more and launch that. Or it is parked, and has no time to launch those that it has. */
    private boolean isTooLateForMore() {
        if (mayHold() > 0) return isParked() && !canStillLaunch(0);
        return endsSoon() && secondsLeft() < SPARE + ONE_MORE + toTheNextBall() / FETCHES + settles + each * times(1) + toHome();
    }

    /** About how many inches it is from here to its launch place, if the robot gets the ball on the way that is least out of its way. */
    private double toTheNextBall() {
        Pose here = robot.pose(), goal = launchPlace();
        double least = Double.MAX_VALUE;
        for (SeenBall ball : robot.traffic().ballsSoFar()) {
            if (!mayTake(ball)) continue;
            least = Math.min(least, Math.hypot(ball.x - here.x, ball.y - here.y) + Math.hypot(ball.x - goal.x, ball.y - goal.y));
        }
        return least < Double.MAX_VALUE ? least : ANYWHERE;
    }

    /** Whether the match is nearly over. Then the robot works out every so often how long its ways take. */
    private boolean endsSoon() {
        double left = secondsLeft(), now = robot.secondsSinceStart();
        if (!robot.isStarted() || left <= 0 || left > LONG || !isPlaceKnown()) return false;
        boolean first = now < askedAt || now - askedAt > WAYS * ASKS + 1;
        if (!first && now - askedAt < ASKS) return true;
        askedAt = now;
        Pose launch = launchesAt != null ? launchesAt : launchPlace();
        for (int i = first ? WAYS : 1; i > 0; i--) {
            asksFor = (asksFor + 1) % WAYS;
            Pose here = asksFor == 2 ? launch : robot.pose();
            takes[asksFor] = seconds(here, asksFor == 1 ? launch : parkingPlace(here));
        }
        return true;
    }

    /** About how many seconds a way takes if nothing holds the robot up. */
    private double seconds(Pose from, Pose to) {
        return robot.drive.secondsBetween(from, to, !robot.robotWatchers().isEmpty() && !wasAggressive);
    }

    /** Seconds to drive home from here. */
    private double home() {
        return takes[0] * slower;
    }

    /** Seconds until its balls are gone. */
    private double toLaunch() {
        return takes[1] * slower + settles + each * times(mayHold());
    }

    /** Seconds to drive home after that. */
    private double toHome() {
        return takes[2] * slower;
    }

    /**
     * Whether there are balls to launch, and time for that. It has to be able to park after that, too, unless the balls bring more points.
     *
     * @param sooner it needs so many seconds less than one that stands here
     */
    private boolean canStillLaunch(double sooner) {
        int balls = mayHold();
        if (!launches || balls == 0) return false;
        return !endsSoon() || secondsLeft() > toLaunch() + (balls < PARKING ? toHome() : 0) - sooner;
    }

    /** Whether a part of the robot is in its LOADING ZONE. */
    public boolean isParked() {
        Pose p = alliance.pose(robot.pose()); // as red sees it
        return Obstacle.box("LOADING ZONE", ZONE - HALF_ZONE, -Biobuzz.WALL, ZONE + HALF_ZONE, ZONE_ENDS).touches(p, length, width, -1);
    }

    private boolean isPlaceKnown() {
        return !robot.drive.localization().isGuess() && !robot.drive.isLost();
    }

    /** How many balls are in the robot. Without a sensor for that, it only knows of those that its webcam has seen before it drove over them. */
    private int held() {
        int sure = surely();
        return sure >= 0 ? sure : robot.traffic().holds();
    }

    /** The same, but if nothing counts them, there may be some if the intake has run. */
    private int mayHold() {
        boolean counts = surely() >= 0 || robot.traffic().looksForBalls();
        return counts ? held() : hasCollected ? MOST : 0;
    }

    /** It pushes so many times to launch them. A webcam may have overlooked some. */
    private int times(int balls) {
        return surely() < 0 ? Math.max(MOST, balls) : balls;
    }

    private void emptied() {
        robot.emptied();
        hasCollected = false;
    }

    /** The same if a sensor says so, see {@link BiobuzzRobot#held}, or -1. */
    private int surely() {
        return Balls.held(robot, balls);
    }

    /** Whether a button of the team's own launches right now: the launcher is fast enough, and something pushes the balls into it. */
    private boolean hasLaunched() {
        boolean feeds = !isLaunching && Balls.push(robot, feeders) && Balls.areFast(launchers);
        double now = robot.secondsSinceStart();
        if (!feeds) feedsSince = Double.NaN;
        else if (Double.isNaN(feedsSince)) feedsSince = now;
        return now - feedsSince > LAUNCHES;
    }

    /** For the Driver Station: which opening is up as far as the robot knows, and what else there is to say. */
    public String status() {
        boolean right = hives.audienceIsOpen(alliance) == (alliance == Alliance.RED);
        double seconds = hives.secondsSinceSeen(alliance);
        String who = seconds < 2 ? "The camera sees it."
                : seconds < 600 ? "The camera saw it " + Math.round(seconds) + " s ago." : "No camera has seen it.";
        String problem = places.problem();
        return "The opening on your " + (right ? "RIGHT" : "LEFT") + " is up. " + who + speeds() + counts() + (says.isEmpty() ? "" : "\n" + says)
                + (problem == null ? "" : "\n" + problem);
    }

    /** How many balls are in the robot, and how many it knows of on the floor. Nothing if neither a sensor nor a camera looks for them. */
    private String counts() {
        boolean looks = robot.traffic().looksForBalls();
        if (!looks && balls.held() < 0 && !robot.traffic().hasBallSensors()) return "";
        return "\nBalls: " + held() + " in the robot" + (looks ? ", " + robot.traffic().ballsSoFar().size() + " seen on the floor." : ".");
    }

    private String speeds() {
        if (launchers.isEmpty()) return "";
        double inches = launchPlace().distanceTo(opening());
        StringBuilder all = new StringBuilder("\nIt launches with ");
        boolean guesses = false;
        for (Flywheel each : launchers) {
            if (each != launchers.get(0)) all.append(" and ");
            all.append(Math.round(each.rpmFor(inches)));
            guesses |= each.isGuessing();
        }
        return all.append(" RPM").append(guesses ? ", which is only a guess. Make it faster or slower until the balls go in." : ".").toString();
    }

    // ---- Places ------------------------------------------------------------------------------------------------------

    /**
     * Facing whichever way takes the least turning, in the half of the LOADING ZONE that is nearer, or in the other one if that isn't free. If
     * neither is, then where there is the most room.
     */
    private Pose parkingPlace(Pose from) {
        return parkingPlace(from, Collections.emptyList());
    }

    /**
     * @param taken where it couldn't get in just now. So somebody stands there, also if nobody has seen that, and the closest of the other
     *     places is the best one then. It is null if there is none any more.
     */
    private Pose parkingPlace(Pose from, List<Pose> taken) {
        // Whoever presses the button again right there wants the robot to go on.
        if (robot.hasPlainWheels() && parks != null && parks.distanceTo(from) < STILL_THERE && isFree(parks) && !isOneOf(taken, parks)) return parks;
        Pose here = alliance.pose(from), best = null;
        double heading = robot.hasPlainWheels() ? getsHome(here) : Math.PI / 2 * Math.round(here.heading / (Math.PI / 2)), most = 0;
        boolean across = Math.abs(Math.sin(heading)) > 0.5;
        double deep = across ? length : width, wide = across ? width : length, near = here.x < ZONE ? -1 : 1, closest = Double.MAX_VALUE;
        Pose free = null;
        for (int i = -1; i < INSIDE.length; i++) {
            double beside = i < 0 ? BESIDE : HALF_ZONE + wide / 2 - INSIDE[i];
            for (int side = 1; side >= -1; side -= 2) {
                Pose place = alliance.pose(new Pose(ZONE + side * near * beside, ZONE_ENDS + deep / 2 - INTO, heading));
                if (isOneOf(taken, place)) continue;
                double room = room(place), away = taken.isEmpty() ? 0 : place.distanceTo(from);
                if (room >= ROOM && away < closest) {
                    free = place;
                    closest = away;
                }
                if (best != null && room <= most) continue;
                best = place;
                most = room;
            }
        }
        return free != null ? free : best;
    }

    private static boolean isOneOf(List<Pose> places, Pose place) {
        for (int i = 0; i < places.size(); i++) if (places.get(i).distanceTo(place) < 1) return true;
        return false;
    }

    /**
     * A robot with plain wheels would have to turn on the spot when it is there, and next to the wall there is hardly room for that. So it parks the
     * way it gets there, with its front or its back to the wall. If its camera should look out for others, it likes to go ahead.
     */
    private double getsHome(Pose here) {
        double dx = ZONE - here.x, dy = ZONE_ENDS - here.y, far = Math.sqrt(dx * dx + dy * dy);
        if (-dy < length / 2) return Math.PI / 2 * Math.round(here.heading / (Math.PI / 2)); // it is beside it already
        double turn = Math.abs(Angles.wrap(Math.atan2(dy, dx) - here.heading));
        double looksOut = robot.robotWatchers().isEmpty() || wasAggressive ? 0 : far / BLIND;
        return turn / TURNS < (Math.PI - turn) / TURNS + looksOut ? -Math.PI / 2 : Math.PI / 2;
    }

    /** Whether no other robot stands there, as far as this one knows. */
    private boolean isFree(Pose place) {
        return room(place) >= ROOM;
    }

    /** How many inches away the closest other robot would be. */
    private double room(Pose place) {
        List<Traffic.Other> others = robot.traffic().others();
        double least = Double.MAX_VALUE;
        for (int i = 0; i < others.size(); i++) {
            Traffic.Other o = others.get(i);
            least = Math.min(least, Obstacle.circle("robot", o.x, o.y, o.radius()).clearance(place, length, width));
        }
        return least;
    }

    private boolean knowsPlace() {
        if (isPlaceKnown()) return true;
        refuses("The robot doesn't know where it is. Run an autonomous first, or put it into the corner at your left hand,"
                + " its back against your wall, and hold BACK for a second.");
        return false;
    }

    private boolean canCollect() {
        if (Balls.canCollect(balls)) return true;
        refuses("The robot doesn't know what takes its balls in. Put your intake into Robot.java.");
        return false;
    }

    private boolean canCycle() {
        if (!canCollect()) return false;
        blind = isOver = false;
        if (!robot.robotWatchers().isEmpty()) return looks() && knowsPlace();
        refuses("For that, the robot needs a webcam that sees the floor in front of it. See docs/teleport.md.");
        return false;
    }

    /** Whether a webcam sees the floor. If there is one, but its cable is loose, the driver hears about that. */
    private boolean looks() {
        if (robot.robotWatchers().isEmpty()) return false;
        if (robot.traffic().floor().sees()) return true;
        refuses("The webcam that sees the floor sends no pictures, so you have to drive.");
        return false;
    }

    private void refuses(String why) {
        says = why;
        robot.buzz(1);
    }

    // ---- Picking up balls --------------------------------------------------------------------------------------------

    private boolean mayTake(SeenBall ball) {
        return ball.kind == Biobuzz.POLLEN || balls.takesNectar() && ball.kind == Biobuzz.nectar(alliance);
    }

    /** Runs the intake, and drives over the balls that a camera sees. If a driver takes over, or if there are none, only the intake goes on. */
    private final class Collecting extends Command {
        private final boolean tripClears; // it is on its way to the launch place while the intake gets clear
        private final boolean finishes; // it is a step of something that also finishes the match
        private Command intake, clearing; // or null
        private Drive.OverBalls driving; // or null
        private boolean ran, began, drives, done;
        private int until; // so many balls are in
        private double fullAt; // then the robot had them all. Or NaN
        private String failure;

        Collecting(boolean tripClears, boolean finishes) {
            this.tripClears = tripClears;
            this.finishes = finishes;
            named("teleport, collect");
            doing(alliance);
            needs(Balls.collect(balls).needs().toArray());
            runsOthers();
        }

        @Override
        protected void start() {
            ran = began = drives = done = false;
            fullAt = Double.NaN;
            failure = null;
            says = "";
            until = MOST;
            if (!canCollect()) failure = "no intake";
            else if (held() >= MOST && !takesOneMore()) failure = "full";
            done = failure != null;
            if (done) return; // and then the intake goes on getting clear
            ran = true;
            intake = Balls.collect(balls);
            startChild(intake);
        }

        /** The robot may have miscounted. So a driver who asks for more twice gets one more. */
        private boolean takesOneMore() {
            if (uses(robot.drive)) return false; // it is a step of something that launches them now
            double now = robot.secondsSinceStart();
            boolean mayBeWrong = balls.held() < 0 && robot.traffic().mayHaveMiscounted();
            if (mayBeWrong && now - wasFull < ASKS_AGAIN) {
                until = held() + 1;
                return true;
            }
            wasFull = now;
            refuses("The robot has " + held() + " balls, and more are not allowed." + (mayBeWrong ? " Press again if it miscounted." : ""));
            return false;
        }

        @Override
        protected void run() {
            if (finishes && (hasToGo(SPARE) || isTooLateForMore())) isOver = done = true;
            if (done) return;
            if (clearing != null) {
                done = stepChild(clearing);
                return;
            }
            if (intake != null && stepChild(intake)) {
                endChild(intake, false);
                intake = null;
            }
            boolean full = held() >= until;
            if (driving != null) {
                drives();
            } else if (drives && !full) {
                driving = robot.drive.overBalls(Teleport.this::mayTake, () -> until - held())
                        .onTheWayToOne(() -> places.near(hives.audienceIsOpen(alliance)));
                startChild(driving);
            } else if (!began) {
                began = true;
                boolean steers = robot.isSteered() && !uses(robot.drive);
                blind = !steers && !looks();
                String why = steers ? "somebody steers" : blind ? "no camera" : !knowsPlace() ? "nowhere to go" : null;
                drives = why == null;
                if (drives) takes(robot.drive); // from the next loop on
                else letsGo(why);
            }
            if (!full) {
                fullAt = Double.NaN; // one may have jumped out again
            } else if (Double.isNaN(fullAt)) {
                fullAt = elapsed();
            } else if ((elapsed() - fullAt >= PULLS || robot.traffic().surelyHolds() >= until) && !robot.traffic().ballArrives()) {
                if (intake != null) endChild(intake, true); // it would go on
                intake = null;
                robot.longBuzz();
                done = !clears || tripClears || robot.scheduler().using(Teleport.this.intake.get(0)) instanceof Collecting;
                if (done) return;
                toClear = until; // it is a step of something else, which may need the intake next
                clearing = new Clearing();
                startChild(clearing);
            }
        }

        private void drives() {
            if (!stepChild(driving)) return;
            String why = driving.failure();
            endChild(driving, false);
            driving = null;
            if (held() >= until) return;
            if (why == null) robot.longBuzz(); // the next one is too far away
            else if (looks()) refuses("The camera sees no ball that the robot can get.");
            letsGo(why);
        }

        /** It doesn't drive by itself any more, so the driver may steer. But if it is a step of something that also drives, that goes on now. */
        private void letsGo(String why) {
            drives = false;
            gives(robot.drive);
            if (!uses(robot.drive)) return;
            failure = why;
            done = true;
        }

        @Override
        protected boolean goesOnWithout(Object mechanism) {
            if (driving != null) endChild(driving, true);
            driving = null;
            drives = false;
            return true;
        }

        @Override
        protected boolean isDone() {
            return done;
        }

        @Override
        protected void end(boolean interrupted) {
            if (driving != null) endChild(driving, interrupted);
            if (intake != null) endChild(intake, true); // it would go on
            if (clearing != null) endChild(clearing, interrupted);
            else if (clears && ran) toClear = until; // the intake turns on for a moment, and one more may get in
            driving = null;
            intake = clearing = null;
        }

        @Override
        protected String failure() {
            return failure;
        }
    }

    // ---- Keeping a fifth ball out ------------------------------------------------------------------------------------

    private enum Clears { WAITS, PUSHES, TAKES }

    /** Nobody has taken care of the intake since it has stopped. Whoever uses it for something else by now knows better what to do with it. */
    private boolean isLeftToClear() {
        if (toClear == 0) return false;
        for (int i = 0; i < intake.size(); i++) if (!robot.scheduler().isIdle(intake.get(i))) toClear = 0;
        return toClear > 0;
    }

    /**
     * The intake has just stopped. If the robot has all the balls that it may have, one more may touch the intake, or be half way in. So once that
     * stands still, it turns around for a moment, and longer than that if a sensor has seen one more come in. If the last one that should stay comes
     * along, the intake takes it in again. Without a sensor nobody would notice that, so then the intake does nothing.
     */
    private final class Clearing extends Command {
        private Command turns; // makes the intake turn, or null as long as it stands still
        private Clears step;
        private boolean full, done;
        private int most, tries, again; // it has turned around so many times, and has taken the last one in again so many times
        private double since, thereAt; // this step goes on since then, and then there was still one too many
        private double atLeast; // the intake turns around for so many seconds

        Clearing() {
            named("teleport, clear the intake");
            needs(intake.toArray());
            runsOthers();
        }

        @Override
        protected void start() {
            most = toClear;
            toClear = tries = again = 0;
            thereAt = 0;
            done = most == 0;
            full = surely() >= most;
            if (!done) next(Clears.WAITS);
        }

        @Override
        protected void run() {
            done |= isLaunching;
            if (done) return;
            boolean ends = turns != null && stepChild(turns), moves = robot.traffic().ballArrives();
            double now = elapsed();
            int sure = surely();
            full |= sure >= most;
            if (sure > most || moves) thereAt = now;
            double lasts = now - since;
            isClearing = step != Clears.WAITS || lasts <= STOPS;
            if (step == Clears.TAKES) {
                if (lasts > LONGEST) again = TRIES; // that one is gone
                if (ends || sure >= most && !moves || lasts > LONGEST) next(Clears.WAITS);
            } else if (full && isClearing && sure < most) { // the last one has come along
                full = again++ < TRIES;
                next(full ? Clears.TAKES : Clears.WAITS); // and it goes without that one if it comes along each time
            } else if (step == Clears.WAITS) {
                if (!isClearing) waits(sure, lasts);
            } else if (lasts > LONGEST) {
                tries = TRIES; // something hangs in front of the sensor
                next(Clears.WAITS);
            } else if (lasts > atLeast && now - thereAt > IS_OUT) {
                next(Clears.WAITS);
            }
        }

        /** A team that counts its balls itself may not notice if the last one comes along. So then it only does that if there is one too many. */
        private void waits(int sure, double lasts) {
            if (sure > most ? tries < TRIES : sure == most && tries == 0 && robot.traffic().surelyHolds() >= 0) {
                tries++;
                atLeast = sure > most ? 0 : BACK;
                next(Clears.PUSHES);
            } else {
                done = lasts > WATCHES;
            }
        }

        private void next(Clears what) {
            if (turns != null) endChild(turns, true); // it would go on
            step = what;
            since = elapsed();
            isClearing = true;
            turns = what == Clears.WAITS ? null : what == Clears.TAKES ? balls.collect() : Balls.giveBack(balls);
            if (turns != null) startChild(turns);
        }

        @Override
        protected boolean isDone() {
            return done;
        }

        @Override
        protected void end(boolean interrupted) {
            if (turns != null) endChild(turns, true);
            turns = null;
            if (interrupted && isClearing) toClear = most; // there is something left to do
            isClearing = false;
        }
    }

    // ---- Driving home ------------------------------------------------------------------------------------------------

    /** Drives to a free place in the LOADING ZONE. If that turns out to be taken, it drives to another one. */
    private final class Parking extends Command {
        private final List<Pose> taken = new ArrayList<>(); // places that it couldn't get into
        private Command driving; // or null once it is there
        private Pose goal;
        private double lookedAt;
        private int tried;
        private boolean done;

        Parking() {
            named("teleport, park");
            doing(alliance);
            needs(robot.drive);
            runsOthers();
        }

        @Override
        protected void start() {
            driving = null;
            tried = 0;
            taken.clear();
            done = !knowsPlace();
            if (!done) goesTo(parkingPlace(robot.pose()));
        }

        private void goesTo(Pose place) {
            goal = parks = place;
            lookedAt = elapsed();
            driving = drives(() -> place);
            startChild(driving);
        }

        @Override
        protected void run() {
            if (done) return;
            if (elapsed() - lookedAt > LOOKS && !isFree(goal)) {
                lookedAt = elapsed();
                Pose other = parkingPlace(robot.pose());
                if (room(other) > room(goal) + 1) {
                    endChild(driving, true);
                    goesTo(other);
                }
            }
            if (!stepChild(driving)) return;
            endChild(driving, false);
            driving = null;
            // Without a camera, it only knows now that somebody stands there. There may be room beside that one.
            taken.add(goal);
            Pose other = isParked() || tried++ == ELSEWHERE ? null : parkingPlace(robot.pose(), taken);
            done = other == null;
            if (!done) goesTo(other);
        }

        @Override
        protected boolean isDone() {
            return done;
        }

        @Override
        protected void end(boolean interrupted) {
            if (driving != null) endChild(driving, interrupted);
        }
    }

    // ---- One trip ----------------------------------------------------------------------------------------------------

    /** Drives to a launch place, and launches there. If the HIVE tips meanwhile, it goes to the other opening. */
    private final class Trip extends Command {
        private final boolean isLast; // it parks after that, and nobody has to say how it drives
        private boolean aggressive;
        private Drive.FindWay way; // it drives to its launch place, or null
        private Command helping, launching, aims; // each of them runs, or is null
        private Pose stands; // where it launches from
        private Command next; // it launches with this once nobody else uses the mechanisms any more
        private boolean helps, audienceSide, done;
        private double inches, degrees; // from the launch place to the opening, and how far that is to the left of its front there
        private double setOutAt, thought; // it set out then, and thought that it would drive for so many seconds, or NaN before it knew where to
        private String failure;
        private int tried; // so many places besides the first one
        private int asked; // it launches so many balls
        private double thereAt, lastLoop, pushed; // so many seconds of balls going into the launcher
        private boolean fast;

        Trip(boolean aggressive, boolean isLast) {
            this.aggressive = aggressive;
            this.isLast = isLast;
            named(isLast ? "teleport, last launch" : aggressive ? "teleport, aggressive" : "teleport, safe");
            doing(alliance, aggressive, isLast);
            needs(robot.drive);
            needs(Balls.getReady(balls).needs().toArray());
            runsOthers();
        }

        @Override
        protected void start() {
            done = false;
            failure = null;
            says = "";
            if (!knowsPlace()) {
                failure = "nowhere to go";
                done = true;
                return;
            }
            // Whoever changes the mode on the way still wants to go back to where the first trip began.
            if (robot.secondsSinceStart() - endedAt > 0.2 || cameFrom == null) cameFrom = robot.pose();
            if (isLast) aggressive = wasAggressive;
            wasAggressive = aggressive;
            helps = false;
            setsOut();
            helps();
        }

        /** Gets the launcher ready, as soon as the intake pushes no ball into it any more. */
        private void helps() {
            if (helps || feedsLauncher && (isClearing || toClear > 0)) return;
            helps = true;
            helping = balls.getReady(this::inches, this::degrees);
            startChild(helping);
        }

        /** To the opening, from where it will launch. Once it is there, from where it really is. */
        private double inches() {
            return way != null ? inches : robot.drive.distanceTo(Biobuzz.hive(alliance, audienceSide));
        }

        /** The same for a turret. If that followed the opening on the way, it might come to its end, and had to go all the way back. */
        private double degrees() {
            return way != null ? degrees : robot.drive.directionTo(Biobuzz.hive(alliance, audienceSide));
        }

        private void setsOut() {
            audienceSide = hives.audienceIsOpen(alliance);
            tried = 0;
            goesTo(places.at(audienceSide));
            setOutAt = elapsed();
            thought = Double.NaN;
        }

        /** Goes to the one of these places that it reaches soonest. The last time, it is the one from which it is home soonest. */
        private void goesTo(List<LaunchPlaces.Place> all) {
            if (way != null) endChild(way, true);
            launchesAt = null;
            LaunchPlaces.Place usual = all.get(0);
            Vec2 opening = Biobuzz.hive(alliance, audienceSide);
            inches = usual.pose.distanceTo(opening);
            degrees = Balls.direction(usual.pose, opening);
            way = robot.drive.findWayTo(usual.pose);
            for (int i = 1; i < all.size(); i++) way.orTo(all.get(i).pose, costs(all.get(i)) - costs(usual));
            if (aggressive) way.aggressive();
            else if (!isLast || !robot.robotWatchers().isEmpty()) way.safe();
            startChild(way);
        }

        private double costs(LaunchPlaces.Place p) {
            double home = isLast ? seconds(p.pose, parkingPlace(p.pose)) : 0;
            return p.costs + (home < Double.MAX_VALUE ? home : 0);
        }

        /** Somebody stands there and can't be pushed away. So it goes to the closest place that may be free. False if there is none. */
        private boolean goesElsewhere(Pose there) {
            Pose here = robot.pose();
            LaunchPlaces.Place best = null;
            if (tried++ == ELSEWHERE) return false;
            for (LaunchPlaces.Place p : places.at(audienceSide)) {
                if (p.pose.distanceTo(there) < 1 || room(p.pose) < MAY_FIT) continue;
                if (best == null || p.pose.distanceTo(here) < best.pose.distanceTo(here)) best = p;
            }
            if (best != null) goesTo(Collections.singletonList(best));
            return best != null;
        }

        @Override
        protected void run() {
            keepsIntake = false;
            for (Object each : intake) keepsIntake |= uses(each);
            if (done) return;
            helps();
            if (helping != null && stepChild(helping)) {
                endChild(helping, false);
                helping = null;
            }
            if (way != null) drives();
            else launches();
        }

        private void drives() {
            if (hives.audienceIsOpen(alliance) != audienceSide) {
                setsOut();
                return;
            }
            boolean arrives = stepChild(way);
            launchesAt = way.goal();
            if (Double.isNaN(thought) && way.goal() != null) thought = seconds(robot.pose(), way.goal());
            if (!arrives) return;
            endChild(way, false); // it holds its place until something else moves it
            Pose there = way.goal();
            way = null;
            if (there == null || robot.pose().distanceTo(there) > THERE) {
                if (there != null && goesElsewhere(there)) return;
                failure = "no way";
                refuses("Something is in the way to the launch place.");
                done = true;
                return;
            }
            asked = 0;
            stands = there;
            thereAt = elapsed();
            if (thought > 1) slower += LEARNS * (Math.max(1, Math.min(MUCH_LONGER, (thereAt - setOutAt) / thought)) - slower);
            isThere();
        }

        /** It launches as soon as the intake has got clear. Only then it is known how many balls there are. */
        private void isThere() {
            int held = surely();
            if (!launches || held == 0) {
                ends();
                return;
            }
            if (isClearing) return;
            asked = times(held());
            next = balls.launch(asked);
            takes(next.needs().toArray());
        }

        private void launches() {
            if (hives.audienceIsOpen(alliance) != audienceSide) {
                // It has tipped, or a camera sees from here that it did that before. Balls may only go into the opening that is up (rule G417), so
                // whatever is left goes to the other side. Without a sensor, nobody knows how many that are, unless not even one has gone.
                boolean noneYet = launching == null || pushed < NONE_YET * each;
                next = null;
                if (launching != null) stopsLaunching(true);
                int left = surely();
                if (left > 0 || left < 0 && noneYet) setsOut();
                else ends();
                return;
            }
            if (asked == 0) {
                isThere();
                return;
            }
            if (next != null) {
                launching = next;
                next = null;
                if (Balls.useTheSame(helping, launching)) {
                    endChild(helping, false);
                    helping = null;
                }
                lastLoop = elapsed();
                pushed = 0;
                fast = false;
                isLaunching = true;
                startChild(launching);
            }
            if (launching != null) {
                aimsAgain();
                boolean finished = stepChild(launching);
                watch();
                if (!finished) return;
                if (pushed > 0) {
                    each = pushed / asked;
                    settles = Math.max(0, elapsed() - thereAt - pushed);
                }
                pushed = Double.POSITIVE_INFINITY;
                stopsLaunching(false);
            }
            ends();
        }

        /** Something may push the robot away while it launches. */
        private void aimsAgain() {
            if (aims != null) {
                if (!stepChild(aims)) return;
                endChild(aims, false);
                aims = null;
                return;
            }
            aims = Balls.aimsAgain(robot, balls, stands, Biobuzz.hive(alliance, audienceSide));
            if (aims != null) startChild(aims);
        }

        /** For how long balls have gone into the launcher by now. Each of them slows that down for a moment, but it goes on. */
        private void watch() {
            double now = elapsed();
            boolean turns = rollers.isEmpty();
            for (int i = 0; i < rollers.size(); i++) turns |= rollers.get(i).power() != 0;
            fast |= Balls.areFast(launchers);
            if (fast && turns) pushed += now - lastLoop;
            lastLoop = now;
        }

        /** If somebody stops it half way, the rest counts for the next time. */
        private void stopsLaunching(boolean interrupted) {
            if (aims != null) endChild(aims, true);
            aims = null;
            endChild(launching, interrupted);
            launching = null;
            isLaunching = false;
            if (pushed > NEARLY_ALL * each * asked) {
                int more = surely() - asked; // so many have got in meanwhile
                emptied();
                if (more > 0) robot.traffic().hasInside(more);
            } else {
                robot.traffic().launched((int) (pushed / each));
            }
        }

        /** The driver feels that it is their turn again. */
        private void ends() {
            if (!isLast) robot.longBuzz();
            done = true;
        }

        @Override
        protected boolean isDone() {
            return done;
        }

        @Override
        protected void end(boolean interrupted) {
            if (way != null) endChild(way, interrupted);
            if (launching != null) stopsLaunching(interrupted);
            if (helping != null) endChild(helping, interrupted);
            way = null;
            launchesAt = null;
            launching = helping = next = null;
            keepsIntake = false;
            endedAt = robot.secondsSinceStart();
        }

        @Override
        protected String failure() {
            return failure;
        }
    }
}
