package io.github.rejatkrishnan.lodestar.season;

import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.Drive;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Commands;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.Roller;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.plan.SeenBall;
import io.github.rejatkrishnan.lodestar.plan.Traffic;
import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

/**
 * Driver control for BIOBUZZ in which the driver only picks up balls and presses a button. The robot then drives to its launch place by itself,
 * around everything that stands on the field, and launches. It goes to the opening of the HIVE that is up.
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
 * <p>It launches with the launcher and the intake from Robot.java, see {@link BiobuzzRobot}, and stands where the launcher's nearest
 * {@code .shot(inches, rpm)} says. Another place goes into Robot.java as {@code game(new Biobuzz().launchesFrom(x, y, heading))}, or a
 * driver shows it to the robot, see {@link #learnsThisPlace}. How fast the launcher has to turn, drivers can find out, too, see
 * {@link #launchFaster}.
 */
public final class Teleport {
    /** Driver control takes so many seconds. The gamepad buzzes so many seconds before the last moment to drive home. */
    private static final double LASTS = 120, EARLIER = 3;

    /** With more seconds left than this, nobody has to think of driving home. After that, it works out every so often how long that takes. */
    private static final double LONG = 20, ASKS = 0.5;

    /** The robot is there if it is no more than so many inches away. */
    private static final double THERE = 3;

    /** While somebody is in the way, it looks every so many seconds for a launch place that is free. It keeps so many inches away from others. */
    private static final double LOOKS = 0.5, ROOM = 2.5;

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

    /** A driver who presses the button again within so many seconds knows better how many balls there are. */
    private static final double ASKS_AGAIN = 3;

    /** The middle of the LOADING ZONE along x, half its length, and where it ends along y. The robot reaches so many inches into it. */
    private static final double ZONE = -35.25, HALF_ZONE = 11.35, ZONE_ENDS = -59.1, INTO = 4;

    /** Two robots fit into the LOADING ZONE side by side. Each of them is so many inches away from its middle. */
    private static final double BESIDE = 10.5;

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
    private double each = Balls.EACH; // it needs so many seconds to launch one ball
    private double wasFull = Double.NEGATIVE_INFINITY; // when it last said that it has enough balls
    private Pose cameFrom; // where the last trip began, or null
    private boolean wasAggressive;
    private double endedAt = Double.NEGATIVE_INFINITY, askedAt = Double.NEGATIVE_INFINITY, home;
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
        places = new LaunchPlaces(robot, balls.launchFrom());
        length = robot.length() > 0 ? robot.length() : LARGEST;
        width = robot.width() > 0 ? robot.width() : LARGEST;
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
        robot.scheduler().when(this::isTimeToPark).onPress(() -> robot.buzz(4));
        robot.scheduler().when(this::hasLaunched).onPress(robot::emptied).onRelease(Commands.run(robot::emptied));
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
     * Drives to the launch place and launches. It stops for other robots that a camera sees, or goes around them. If somebody stands on the
     * launch place, it takes one beside it. See {@link Drive.FindWay#safe}: without a camera that sees the floor, it only drives slowly.
     */
    public Command safe() {
        return new Trip(false);
    }

    /** The same at full speed, and it pushes other robots aside. See {@link Drive.FindWay#aggressive}. */
    public Command aggressive() {
        return new Trip(true);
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
        return new Collecting(false);
    }

    /**
     * Picks up balls and launches them, again and again, for as long as the button is held. See {@link #collect} and {@link #safe}. It needs a webcam
     * that sees the floor. Pushing a stick ends it.
     */
    public Command cycles() {
        robot.seenBalls(); // from now on, the cameras look for them
        Command trip = clears ? safe().with(new Clearing()) : safe(), once = new Collecting(clears).then(trip.onlyIf(() -> held() != 0));
        Command all = launches ? once.repeatedly().until(() -> blind) : once;
        return Commands.either(this::canCycle, all, Commands.nothing()).named("teleport, cycles");
    }

    /** Drives back to where the last trip began, to pick up the next balls. */
    public Command back() {
        return Commands.either(() -> cameFrom != null, drives(() -> cameFrom), Commands.run(() -> refuses("There was no trip yet to go back from.")))
                .named("teleport, back");
    }

    /** Drives to the LOADING ZONE and parks: 5 points at the end of the match. */
    public Command park() {
        return drives(this::parkingPlace).named("teleport, park");
    }

    /** Robots that see others are careful with them. The others would only be slow. */
    private Command drives(Supplier<Pose> to) {
        return Commands.either(() -> robot.robotWatchers().isEmpty() || wasAggressive, robot.drive.findWayTo(to), robot.drive.findWayTo(to).safe());
    }

    /**
     * Takes the place where the robot is now for its launch place, once a button has been held for a second. The robot knows it from then on,
     * also after it has been switched off, and works out the same place at the other opening and for the other alliance.
     *
     * <pre>{@code when(() -> gamepad1.dpad_up).whileHeld(teleport.learnsThisPlace());}</pre>
     */
    public Command learnsThisPlace() {
        return Commands.sequence(Commands.waitSeconds(HELD), Commands.run(() -> {
            if (!knowsPlace()) return;
            places.learn(alliance);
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

    /** Where it would launch from now. */
    public Pose launchPlace() {
        return places.at(alliance, hives.audienceIsOpen(alliance)).get(0);
    }

    /** The middle of the opening that is up, to aim at. */
    public Vec2 opening() {
        return hives.opening(alliance);
    }

    /** Seconds until the match ends, counted from START. The clock on the field is the one that counts. */
    public double secondsLeft() {
        return Math.max(0, LASTS - robot.secondsSinceStart());
    }

    /** True once the robot should drive home to park in time. The gamepad buzzes then. */
    public boolean isTimeToPark() {
        double left = secondsLeft(), now = robot.secondsSinceStart();
        if (!robot.isStarted() || left <= 0 || left > LONG || isParked() || !isPlaceKnown()) return false;
        if (now - askedAt > ASKS || now < askedAt) {
            askedAt = now;
            home = robot.drive.secondsTo(parkingPlace());
            if (!robot.robotWatchers().isEmpty()) home *= 1.5; // it is careful then
        }
        return left < home + EARLIER;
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

    /** Facing whichever way takes the least turning, in the half of the LOADING ZONE that is free, or else in the nearer one. */
    private Pose parkingPlace() {
        Pose here = alliance.pose(robot.pose());
        double heading = Math.PI / 2 * Math.round(here.heading / (Math.PI / 2));
        double deep = Math.abs(Math.sin(heading)) > 0.5 ? length : width, sign = here.x < ZONE ? -1 : 1;
        Pose near = alliance.pose(new Pose(ZONE + sign * BESIDE, ZONE_ENDS + deep / 2 - INTO, heading));
        Pose far = alliance.pose(new Pose(ZONE - sign * BESIDE, ZONE_ENDS + deep / 2 - INTO, heading));
        return isFree(near) || room(far) < room(near) ? near : far;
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
        blind = false;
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

    /** Runs the intake, and drives over the balls that a camera sees. If a driver takes over, or if there are none, only the intake goes on. */
    private final class Collecting extends Command {
        private final boolean tripClears; // it is on its way to the launch place while the intake gets clear
        private Command intake, clearing; // or null
        private Drive.OverBalls driving; // or null
        private boolean ran, began, drives, done;
        private int until; // so many balls are in
        private double fullAt; // then the robot had them all. Or NaN
        private String failure;

        Collecting(boolean tripClears) {
            this.tripClears = tripClears;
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
                driving = robot.drive.overBalls(this::mayTake, () -> until - held()).onTheWayTo(() -> launchPlace().position());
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

        private boolean mayTake(SeenBall ball) {
            return ball.kind == Biobuzz.POLLEN || balls.takesNectar() && ball.kind == Biobuzz.nectar(alliance);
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

    // ---- One trip ----------------------------------------------------------------------------------------------------

    /** Drives to a launch place, and launches there. If the HIVE tips meanwhile, it goes to the other opening. */
    private final class Trip extends Command {
        private final boolean aggressive;
        private Command driving, helping, launching; // each of them runs, or is null
        private Command next; // it launches with this once nobody else uses the mechanisms any more
        private boolean helps, audienceSide, done;
        private Pose goal;
        private double lookedAt;
        private String failure;
        private int asked; // it launches so many balls
        private double lastLoop, pushed; // so many seconds of balls going into the launcher
        private boolean fast;

        Trip(boolean aggressive) {
            this.aggressive = aggressive;
            named(aggressive ? "teleport, aggressive" : "teleport, safe");
            doing(alliance, aggressive);
            needs(robot.drive);
            needs(balls.getReady(() -> 0).needs().toArray());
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
            wasAggressive = aggressive;
            helps = false;
            helps();
            setsOut();
        }

        /** Gets the launcher ready, as soon as the intake pushes no ball into it any more. */
        private void helps() {
            if (helps || feedsLauncher && (isClearing || toClear > 0)) return;
            helps = true;
            helping = balls.getReady(this::inches);
            startChild(helping);
        }

        /** To the opening, from where it will launch. Once it is there, from where it really is. */
        private double inches() {
            Vec2 opening = Biobuzz.hive(alliance, audienceSide);
            return driving != null && goal != null ? goal.distanceTo(opening) : robot.drive.distanceTo(opening);
        }

        private void setsOut() {
            audienceSide = hives.audienceIsOpen(alliance);
            goesTo(freePlace());
        }

        private void goesTo(Pose place) {
            if (driving != null) endChild(driving, true);
            goal = place;
            Drive.FindWay way = robot.drive.findWayTo(place);
            driving = aggressive ? way.aggressive() : way.safe();
            startChild(driving);
            lookedAt = elapsed();
        }

        private Pose freePlace() {
            List<Pose> all = places.at(alliance, audienceSide);
            if (!aggressive) for (Pose p : all) if (isFree(p)) return p;
            return all.get(0);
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
            if (driving != null) drives();
            else launches();
        }

        private void drives() {
            if (hives.audienceIsOpen(alliance) != audienceSide) {
                setsOut();
                return;
            }
            if (!aggressive && robot.drive.isWaiting() && elapsed() - lookedAt > LOOKS) {
                lookedAt = elapsed();
                Pose free = freePlace();
                if (free.distanceTo(goal) > 1) {
                    goesTo(free);
                    return;
                }
            }
            if (!stepChild(driving)) return;
            endChild(driving, false); // it holds its place until something else moves it
            driving = null;
            if (robot.pose().distanceTo(goal) > THERE) {
                failure = "no way";
                refuses("Something is in the way to the launch place.");
                done = true;
                return;
            }
            asked = 0;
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
            asked = held < 0 ? Math.max(MOST, held()) : held;
            next = balls.launch(asked);
            takes(next.needs().toArray());
        }

        private void launches() {
            if (hives.audienceIsOpen(alliance) != audienceSide) {
                // It has tipped. Balls may only go into the opening that is up (rule G417), so whatever is left goes to the other side.
                next = null;
                if (launching != null) stopsLaunching(true);
                if (surely() > 0) setsOut();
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
                boolean finished = stepChild(launching);
                watch();
                if (!finished) return;
                if (pushed > 0) each = pushed / asked;
                pushed = Double.POSITIVE_INFINITY;
                stopsLaunching(false);
            }
            ends();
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
            endChild(launching, interrupted);
            launching = null;
            isLaunching = false;
            if (pushed > NEARLY_ALL * each * asked) {
                int more = surely() - asked; // so many have got in meanwhile
                robot.emptied();
                if (more > 0) robot.traffic().hasInside(more);
            } else {
                robot.traffic().launched((int) (pushed / each));
            }
        }

        /** The driver feels that it is their turn again. */
        private void ends() {
            robot.longBuzz();
            done = true;
        }

        @Override
        protected boolean isDone() {
            return done;
        }

        @Override
        protected void end(boolean interrupted) {
            if (driving != null) endChild(driving, interrupted);
            if (launching != null) stopsLaunching(interrupted);
            if (helping != null) endChild(helping, interrupted);
            driving = launching = helping = next = null;
            keepsIntake = false;
            endedAt = robot.secondsSinceStart();
        }

        @Override
        protected String failure() {
            return failure;
        }
    }
}
