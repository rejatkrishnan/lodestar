package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;
import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.Drive;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.Words;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.control.PathFollower;
import io.github.rejatkrishnan.lodestar.dashboard.Dashboard;
import io.github.rejatkrishnan.lodestar.dashboard.DrawnPaths;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.Mechanism;
import io.github.rejatkrishnan.lodestar.mechanism.PositionMotor;
import io.github.rejatkrishnan.lodestar.mechanism.Roller;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.path.PathBuilder;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.HashSet;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Does what the blocks of the package {@code lodestar} say. Each run of a Blocks program has one of these. Teams don't need this class.
 *
 * <p>All numbers from the blocks are as the red alliance sees the field, also for the blue one.
 */
public final class BlocksProgram implements OpModeManagerNotifier.Notifications {
    /** Seconds for which a driver's order counts when the program doesn't repeat it. */
    private static final double FRESH = 0.3;

    /** When the program has not run a loop for so many seconds, it is time for one. */
    private static final double SOON = 0.02;

    /** A program that asks for the same path again within so many seconds does so in every round of a loop. */
    private static final double AGAIN = 0.5;

    /** Milliseconds from one picture of {@link #save} to the next. */
    private static final int PICTURE = 250;

    /**
     * A block that gets a name, in what FIRST's editor makes of a program. For a block, that is a call with the class, the method and its
     * parameters in one text, then null and what is plugged into it. The groups are the class, the method and the name.
     */
    private static final Pattern NAMES = Pattern.compile("\"lodestar\\.(\\w+) (\\w+)\\([\\w.]+LinearOpMode,java\\.lang\\.String[^\"]*\",\\s*null,"
            + "\\s*'((?:[^'\\\\]|\\\\.)*)'");

    private static BlocksProgram now;

    private final LinearOpMode opMode;
    private final FirstApp app; // null on a laptop
    private volatile boolean over;

    private final BlocksRobot.Description description;
    private LodestarRobot robot; // null until the program has got it ready
    private Alliance alliance = Alliance.RED;
    private Command driving; // the last command that drives to a place, and that place if it is known
    private Pose target;
    private final List<Piece> pieces = new ArrayList<>();
    private Path lastPath; // what they have become the last time, and when that was
    private List<Object> lastWay;
    private double lastPathAt;
    private DrawnPaths drawn; // what the team has drawn in the path maker, once somebody asks for it
    private final Map<String, Path> turned = new HashMap<>(); // some of them, as this alliance drives them

    private final Set<String> askedFor = new HashSet<>(); // since the last loop
    private double loopedAt = Double.NEGATIVE_INFINITY;

    private Drive.StickDrive sticks;
    private double share = 1; // of the top speed
    private Vec2 aim, nextAim; // where the front has to point while the driver drives, or null
    private boolean aims; // somebody has asked for that
    private int rounds; // of the loop with the sticks
    private final Map<PositionMotor, Hand> hands = new HashMap<>();

    /** One line or curve of a path. */
    private static final class Piece {
        final Pose end;
        final Vec2 bend; // null for a line
        int facing; // 1 if the front looks along it, -1 if the back does
        double fastest = Double.NaN;

        Piece(Pose end, Vec2 bend) {
            this.end = end;
            this.bend = bend;
        }

        /** Everything that the blocks have said about it. */
        private List<Object> all() {
            return Arrays.asList(end.x, end.y, end.heading, bend == null ? null : bend.x, bend == null ? null : bend.y, facing, fastest);
        }
    }

    /** What a driver wants of a lift, an arm or a turret. */
    private final class Hand {
        final Command command;
        double power, askedAt;
        int askedIn;

        Hand(PositionMotor it) {
            command = it.manual(() -> seconds() - askedAt < FRESH && rounds - askedIn < 2 ? power : 0);
        }
    }

    /** What belongs to this run of a program. */
    public static synchronized BlocksProgram of(LinearOpMode opMode) {
        if (now == null || now.opMode != opMode || now.over) now = new BlocksProgram(opMode);
        return now;
    }

    private BlocksProgram(LinearOpMode opMode) {
        this.opMode = opMode;
        app = OwnOpMode.elsewhere != null ? null : FirstApp.now();
        if (app != null) app.tell(this); // FIRST's app uses the same OpMode for every run of a Blocks program
        String name = app != null && app.active() == opMode ? app.activeName() : "Robot Setup";
        description = new BlocksRobot.Description(name, BlocksRobot.checkSum(name));
    }

    @Override
    public void onOpModePreInit(OpMode which) {}

    @Override
    public void onOpModePreStart(OpMode which) {}

    @Override
    public void onOpModePostStop(OpMode which) {
        if (which != opMode) return;
        over = true;
        app.forget(this);
    }

    // ---- What the robot has: lodestar.MyRobot ------------------------------------------------------------------

    /** A block says something about the robot. */
    public void says(String block, Object... values) {
        description.add(block, values);
    }

    /** Looks whether all of that is there, writes it down for the other programs, and shows it until somebody presses START or STOP. */
    public void save() {
        List<String> lines = new ArrayList<>();
        BlocksRobot its = null;
        try {
            String why = "This program looks at the robot itself, so it can't do its work in a dry run. Press INIT for it on the Driver Station.";
            if (DryRun.refuses(opMode, why)) {
                lines.add(why);
            } else if (TuningOpModes.isInJava()) {
                lines.add("Your robot is described in Robot.java already. All programs go by that, so you don't need this one.");
            } else {
                its = check(lines);
            }
            while (opMode.opModeInInit()) {
                if (its != null) its.loopBeforeStart(false);
                show(lines, its);
                Thread.sleep(PICTURE);
            }
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt(); // somebody has pressed STOP
        } finally {
            if (its != null) its.close();
        }
    }

    private void show(List<String> lines, BlocksRobot its) {
        Telemetry screen = opMode.telemetry;
        for (String line : lines) screen.addLine(line);
        if (its != null) {
            for (String problem : its.problems()) {
                if (problem.equals(its.notReady())) continue; // that is what comes next anyway
                screen.addLine();
                screen.addLine(problem);
            }
        }
        screen.update();
    }

    /** @return the robot if it has been saved, or null if something is wrong with it */
    private BlocksRobot check(List<String> lines) {
        BlocksRobot its = null;
        String wrong = description.missing();
        try {
            if (wrong == null) {
                its = new BlocksRobot(description);
                Dashboard.showOpMode(description.program);
                its.connect(TuningOpModes.hardware.apply(opMode.hardwareMap));
                BlocksRobot.save(description);
            }
        } catch (IOException e) {
            wrong = "It could not be written to the hub: " + e.getMessage();
        } catch (RuntimeException e) { // such as a name that is not in the configuration
            BlocksRobot.log(e, "The robot is not saved");
            wrong = e.getMessage() != null ? e.getMessage() : e.toString();
        }
        if (wrong != null) {
            if (its != null) its.close();
            lines.add("YOUR ROBOT IS NOT SAVED YET");
            lines.add("");
            lines.add(wrong);
            return null;
        }
        lines.add("YOUR ROBOT IS SAVED");
        lines.add("All your programs know it now. Run this one again whenever you have changed it.");
        lines.add("");
        lines.addAll(whatIsNext(its));
        return its;
    }

    private List<String> whatIsNext(BlocksRobot its) {
        boolean appears = BlocksRobot.showTuningPrograms();
        List<String> lines = new ArrayList<>();
        if (its.notReady() != null) {
            lines.add("NEXT: press STOP. Then run \"" + TuningOpModes.AUTO_TUNE + "\". It is in the list of the TeleOp programs.");
        } else {
            List<String> untuned = new ArrayList<>();
            for (Mechanism m : its.mechanisms()) if (!m.isTunedBy(its.calibration())) untuned.add(m.name());
            lines.add(untuned.isEmpty() ? "It is tuned, too. Press STOP, and drive."
                    : "NEXT: press STOP. Then run \"" + TuningOpModes.TUNE_MECHANISMS + "\" for " + Words.list(untuned, " and ")
                            + ". It is in the list of the TeleOp programs.");
        }
        if (!appears) lines.add("Is it not in the list? Choose \"Restart Robot\" in the menu of the Driver Station.");
        return lines;
    }

    // ---- Getting ready ----------------------------------------------------------------------------------------

    /** Gets the robot ready, which stands at this place. If it is ready already, it only hears where it is. */
    public void startAt(double x, double y, double heading, boolean blue) {
        if (isEnding()) return;
        drivesFor(blue);
        pieces.clear();
        Pose start = alliance.pose(x, y, heading);
        if (robot == null) begins(start);
        else robot.drive.setPose(start);
    }

    /** The same where a drawn path begins. */
    public void startAtPath(String name, boolean blue) {
        if (isEnding()) return;
        Pose start = drawn(name).start();
        startAt(start.x, start.y, start.headingDegrees(), blue);
    }

    /** Gets the robot ready for a driver. It goes on from where the last program has ended. */
    public void getReady(boolean blue) {
        if (isEnding()) return;
        drivesFor(blue);
        if (robot == null) begins(null);
        listensToSticks();
    }

    private void drivesFor(boolean blue) {
        alliance = blue ? Alliance.BLUE : Alliance.RED;
        turned.clear();
    }

    private void begins(Pose start) {
        LodestarRobot its = TuningOpModes.newRobot();
        its.init(opMode, start);
        robot = its;
    }

    /**
     * Looks through the blocks of this program for names of paths and mechanisms that nobody knows. The robot would only find out about them
     * in the middle of a match.
     */
    List<String> wrongNames(LodestarRobot its) {
        Set<String> wrong = new LinkedHashSet<>();
        Matcher m = NAMES.matcher(BlocksRobot.code(description.program));
        while (m.find()) {
            String block = m.group(1) + '.' + m.group(2), name = m.group(3).replaceAll("\\\\(.)", "$1"), problem = null;
            if (block.equals("MyPath.driveDrawn") || block.equals("Auto.startAtPath")) problem = noPath(name);
            else if (m.group(1).equals("Mechanisms") && find(name, its) == null) problem = noMechanism(name, its);
            if (problem != null) wrong.add(problem);
        }
        return new ArrayList<>(wrong);
    }

    /** Waits for START, and says meanwhile whether the robot is ready for it. */
    public void waitForStart() {
        if (isReady("lodestar.Auto.waitForStart")) robot.waitForStart();
    }

    private double seconds() {
        return robot.hardware().clock().seconds();
    }

    /** True once somebody has pressed STOP. From then on, no block does anything. */
    private boolean isEnding() {
        return opMode.isStopRequested();
    }

    /** @return false if the program is about to end, so that there is nothing to do any more */
    private boolean isReady(String block) {
        if (isEnding()) return false;
        if (robot != null) return true;
        throw new IllegalStateException("The robot is not ready for " + block + ". Put the block lodestar.Auto.startAt or"
                + " lodestar.DriverControl.getReady at the beginning of this program, before it waits for START.");
    }

    /**
     * Runs a loop before the program looks at something, unless it has just run one. When it asks for the same thing once more, it has come
     * around again in a loop of its own.
     */
    private boolean looks(String block, String what) {
        if (!isReady(block)) return false;
        if (askedFor.add(block + what) && seconds() - loopedAt < SOON) return true;
        boolean goesOn = loops();
        askedFor.add(block + what);
        return goesOn;
    }

    private boolean loops() {
        boolean goesOn = robot.update();
        loopedAt = seconds();
        askedFor.clear();
        return goesOn;
    }

    // ---- Driving: lodestar.Auto ---------------------------------------------------------------------------------

    private void drives(Command command, Pose where, boolean wait) {
        driving = command;
        target = where;
        if (wait) robot.runAndWait(command);
        else robot.run(command);
    }

    public void driveTo(double x, double y, double heading, boolean wait) {
        if (!isReady("lodestar.Auto.driveTo")) return;
        Pose place = alliance.pose(x, y, heading);
        drives(robot.drive.goTo(place), place, wait);
    }

    public void findWayTo(double x, double y, double heading, boolean wait) {
        if (!isReady("lodestar.Auto.findWayTo")) return;
        Pose place = alliance.pose(x, y, heading);
        drives(robot.drive.findWayTo(place), place, wait);
    }

    public void turnTo(double heading, boolean wait) {
        if (isReady("lodestar.Auto.turnTo")) drives(robot.drive.turnTo(alliance.pose(0, 0, heading).headingDegrees()), null, wait);
    }

    public void face(double x, double y, boolean wait) {
        if (isReady("lodestar.Auto.face")) drives(robot.drive.face(alliance.point(x, y)), null, wait);
    }

    /** @param sides which sides of the robot may touch the wall, such as "back, left" */
    public void squareUp(String sides, boolean inCorner, boolean wait) {
        String block = inCorner ? "lodestar.Auto.squareUpInCorner" : "lodestar.Auto.squareUp";
        if (!isReady(block)) return;
        double[] flat = sides(sides, block, robot.hasPlainWheels());
        drives(inCorner ? robot.drive.squareUpInCorner(flat) : robot.drive.squareUp(flat), null, wait);
    }

    private static final List<String> SIDES = Arrays.asList("front", "left", "back", "right");

    /** @param plain wheels can't push to the side. Then only the front and the back count */
    private static double[] sides(String words, String block, boolean plain) {
        String[] each = BlocksRobot.names(words.toLowerCase(Locale.US));
        double[] all = new double[each.length];
        int count = 0;
        for (String side : each) {
            int quarter = SIDES.indexOf(side);
            if (quarter < 0) {
                throw new IllegalArgumentException("\"" + words + "\" does not say which sides of the robot are flat. Write some of these into "
                        + block + ": front, back, left, right");
            }
            if (!plain || quarter % 2 == 0) all[count++] = quarter == 3 ? -90 : 90 * quarter;
        }
        if (count > 0) return Arrays.copyOf(all, count);
        throw new IllegalArgumentException("With plain wheels, a robot can only push against a wall with its front or its back. Write one of them into "
                + block + ", or both if both are flat: front, back");
    }

    public void stop() {
        if (isReady("lodestar.Auto.stop")) robot.run(robot.drive.stop());
    }

    /** @param fastest inches per second, or 0 for no limit */
    public void limitSpeed(double fastest) {
        if (isReady("lodestar.Auto.limitSpeed")) robot.drive.limitSpeed(fastest > 0 ? fastest : Double.MAX_VALUE);
    }

    public boolean isDriving() {
        return looks("lodestar.Auto.isDriving", "") && robot.drive.isBusy();
    }

    public double inchesLeft() {
        return looks("lodestar.Auto.inchesLeft", "") ? neat(left()) : 0;
    }

    /** Inches until the robot is where the last block wanted it. */
    private double left() {
        if (driving == null || !robot.drive.isBusy()) return 0;
        PathFollower follower = robot.drive.follower();
        if (follower.mode() == PathFollower.Mode.PATH) return follower.distanceRemaining();
        return target == null ? 0 : robot.drive.distanceTo(target.position());
    }

    public void waitUntilThere() {
        if (isReady("lodestar.Auto.waitUntilThere")) while (loops() && robot.drive.isBusy());
    }

    public void waitUntilInchesLeft(double inches) {
        if (isReady("lodestar.Auto.waitUntilInchesLeft")) while (loops() && robot.drive.isBusy() && left() > inches);
    }

    public void waitSeconds(double seconds) {
        if (isReady("lodestar.Auto.waitSeconds")) robot.waitSeconds(seconds);
    }

    // ---- Paths: lodestar.MyPath ----------------------------------------------------------------------------------

    public void lineTo(double x, double y, double heading) {
        if (isReady("lodestar.MyPath.lineTo")) pieces.add(new Piece(alliance.pose(x, y, heading), null));
    }

    public void curveTo(double bendX, double bendY, double x, double y, double heading) {
        if (isReady("lodestar.MyPath.curveTo")) pieces.add(new Piece(alliance.pose(x, y, heading), alliance.point(bendX, bendY)));
    }

    /** @param facing 1 if the front of the robot should look along the last piece, or -1 if the back should */
    public void face(int facing) {
        String block = facing > 0 ? "lodestar.MyPath.faceForward" : "lodestar.MyPath.faceBackward";
        if (isReady(block)) lastPiece(block).facing = facing;
    }

    public void maxSpeed(double inchesPerSecond) {
        if (isReady("lodestar.MyPath.maxSpeed")) lastPiece("lodestar.MyPath.maxSpeed").fastest = inchesPerSecond;
    }

    private Piece lastPiece(String block) {
        if (pieces.isEmpty()) throw new IllegalStateException("Put lodestar.MyPath.lineTo or lodestar.MyPath.curveTo before " + block + ".");
        return pieces.get(pieces.size() - 1);
    }

    /** Drives everything that has been added since the last path, from where the robot is. */
    public void drivePath(boolean wait) {
        if (!isReady("lodestar.MyPath.drive")) return;
        Pose end = lastPiece("lodestar.MyPath.drive").end;
        List<Object> way = new ArrayList<>();
        for (Piece each : pieces) way.add(each.all());
        if (!way.equals(lastWay) || seconds() - lastPathAt > AGAIN) {
            Pose said = robot.isStarted() ? null : robot.drive.placeSaid(); // before START somebody may still carry it to its place
            lastPath = path(said != null ? said : robot.pose());
            lastWay = way;
        }
        lastPathAt = seconds();
        pieces.clear();
        drives(lastPath == null ? robot.drive.goTo(end) : robot.drive.follow(lastPath), lastPath == null ? end : lastPath.end(), wait);
    }

    /** Drives a path that the team has drawn in the path maker. */
    public void driveDrawn(String name, boolean wait) {
        if (!isReady("lodestar.MyPath.driveDrawn")) return;
        Path path = turned.get(name);
        if (path == null) turned.put(name, path = alliance.path(drawn(name)));
        drives(robot.drive.follow(path), path.end(), wait);
    }

    /** A path as it was drawn, for red. */
    private Path drawn(String name) {
        String problem = noPath(name);
        if (problem != null) throw new IllegalArgumentException(problem);
        return drawn.path(name);
    }

    /** Why there is no drawn path with this name, or null if there is one. */
    private String noPath(String name) {
        if (drawn == null) drawn = BlocksPaths.drawn();
        if (drawn.path(name) != null) return null;
        String problem = drawn.problem(name);
        if (problem != null) return "Your path \"" + name + "\" can't be driven. In the path maker, " + problem;
        List<String> all = new ArrayList<>();
        for (String each : drawn.names()) all.add('"' + each + '"');
        return "You have no path called \"" + name + "\". " + (all.isEmpty() ? "There is none yet." : "There is " + Words.list(all, " and ") + ".")
                + " Draw paths at " + Dashboard.ADDRESS + "/paths";
    }

    /** All pieces in one path, or null if the robot is there already. */
    private Path path(Pose from) {
        PathBuilder path = Path.from(from);
        Vec2 at = from.position();
        boolean goes = false;
        for (Piece each : pieces) {
            double heading = each.end.headingDegrees();
            if (at.distanceTo(each.end.position()) < 0.1) { // there is nothing to drive, only to turn
                if (goes) path.turnTo(heading);
                continue;
            }
            goes = true;
            at = each.end.position();
            if (each.bend == null) path.lineTo(at.x, at.y);
            else path.curveTo(each.bend.x, each.bend.y, at.x, at.y);
            if (each.facing > 0) path.faceForward();
            else if (each.facing < 0) path.faceBackward();
            else path.turnTo(heading);
            if (!Double.isNaN(each.fastest)) path.maxSpeed(each.fastest);
        }
        return goes ? path.build() : null;
    }

    // ---- Sticks: lodestar.DriverControl ----------------------------------------------------------------------------

    private void listensToSticks() {
        if (sticks != null) return;
        sticks = robot.driveWith(opMode.gamepad1).driverFacing(alliance.driverFacing()).speed(() -> share);
    }

    /** @param speed from 0 to 1, such as 0.4 for 40% of the top speed */
    public void driveWithSticks(double speed) {
        if (!isReady("lodestar.DriverControl.driveWithSticks")) return;
        listensToSticks();
        share = speed;
        aim = nextAim;
        nextAim = null;
        rounds++;
        loops();
    }

    /** Until the next round of the driver's loop, the front points there. */
    public void aimAt(double x, double y) {
        if (!isReady("lodestar.DriverControl.aimAt")) return;
        listensToSticks();
        nextAim = alliance.point(x, y);
        if (aims) return;
        aims = true;
        sticks.aimAt(() -> aim, 0);
    }

    public void robotCentric() {
        if (!isReady("lodestar.DriverControl.robotCentric")) return;
        listensToSticks();
        sticks.robotCentric();
    }

    /** The robot faces straight away from the driver. */
    public void resetForward() {
        if (isReady("lodestar.DriverControl.resetForward")) robot.drive.setHeading(alliance.driverFacing());
    }

    // ---- Where the robot is: lodestar.Place --------------------------------------------------------------------------

    /** Where the robot is, as the red alliance would see it. */
    private Pose place(String block) {
        return looks(block, "") ? alliance.pose(robot.pose()) : Pose.of(0, 0, 0);
    }

    public double x() {
        return neat(place("lodestar.Place.x").x);
    }

    public double y() {
        return neat(place("lodestar.Place.y").y);
    }

    /** In degrees. */
    public double heading() {
        return neat(place("lodestar.Place.heading").headingDegrees());
    }

    public double distanceTo(double x, double y) {
        return looks("lodestar.Place.distanceTo", x + " " + y) ? neat(robot.drive.distanceTo(alliance.point(x, y))) : 0;
    }

    /** With two digits after the point. More would only make it hard to read on the Driver Station. */
    private static double neat(double value) {
        return Math.rint(100 * value) / 100;
    }

    public boolean isPlaceKnown() {
        return looks("lodestar.Place.isKnown", "") && !robot.drive.localization().isGuess();
    }

    public void setPlace(double x, double y, double heading) {
        if (isReady("lodestar.Place.set")) robot.drive.setPose(alliance.pose(x, y, heading));
    }

    public String status() {
        return looks("lodestar.Place.status", "") ? robot.status() : "";
    }

    // ---- Lifts and launchers: lodestar.Mechanisms ----------------------------------------------------------------------

    public void spin(String name, double rpm, boolean wait) {
        Flywheel launcher = find(name, Flywheel.class, "lodestar.Mechanisms.spin", "a launcher");
        if (launcher == null) return;
        if (wait) robot.runAndWait(launcher.spinUp(rpm));
        else robot.run(launcher.spin(rpm));
    }

    public void moveTo(String name, double position, boolean wait) {
        PositionMotor it = find(name, PositionMotor.class, "lodestar.Mechanisms.moveTo", "a lift, an arm or a turret");
        if (it == null) return;
        if (wait) robot.runAndWait(it.to(position));
        else robot.run(it.to(position));
    }

    /** Moves it for as long as the program says so in each loop. At 0 it goes on with what it does. */
    public void byHand(String name, double power) {
        PositionMotor it = find(name, PositionMotor.class, "lodestar.Mechanisms.byHand", "a lift, an arm or a turret");
        if (it == null) return;
        Hand hand = hands.get(it);
        if (hand == null) hands.put(it, hand = new Hand(it));
        hand.power = power;
        hand.askedAt = seconds();
        hand.askedIn = rounds;
        if (Math.abs(power) > 0.05) robot.run(hand.command);
    }

    public void off(String name) {
        Mechanism it = find(name, Mechanism.class, "lodestar.Mechanisms.off", "");
        if (it instanceof Flywheel) robot.run(((Flywheel) it).off());
        else if (it instanceof Roller) robot.run(((Roller) it).off());
        else if (it != null) throw new IllegalArgumentException("\"" + name + "\" always holds its place, so it cannot be switched off.");
    }

    /** A launcher is at its speed, or a lift is where it should be. */
    public boolean isMechanismReady(String name) {
        String block = "lodestar.Mechanisms.isReady";
        Mechanism it = find(name, Mechanism.class, block, "");
        if (it == null || !looks(block, name)) return false;
        return it instanceof Flywheel ? ((Flywheel) it).ready() : !(it instanceof PositionMotor) || ((PositionMotor) it).atGoal();
    }

    public double position(String name) {
        PositionMotor it = find(name, PositionMotor.class, "lodestar.Mechanisms.position", "a lift, an arm or a turret");
        return it != null && looks("lodestar.Mechanisms.position", name) ? neat(it.position()) : 0;
    }

    public double rpm(String name) {
        Flywheel it = find(name, Flywheel.class, "lodestar.Mechanisms.rpm", "a launcher");
        return it != null && looks("lodestar.Mechanisms.rpm", name) ? Math.rint(it.rpm()) : 0;
    }

    /**
     * Finds a mechanism by the name of its motor. If the robot has only one lift, "lift" will do as well, whatever its motor is called.
     *
     * @param kind what it has to be, in words
     * @return null if the program is about to end
     */
    private <M extends Mechanism> M find(String name, Class<M> type, String block, String kind) {
        if (!isReady(block)) return null;
        Mechanism it = find(name, robot);
        if (it == null) throw new IllegalArgumentException(noMechanism(name, robot));
        if (!type.isInstance(it)) throw new IllegalArgumentException(block + " needs " + kind + ", and \"" + name + "\" is something else.");
        return type.cast(it);
    }

    private static String noMechanism(String name, LodestarRobot its) {
        List<String> all = new ArrayList<>();
        for (Mechanism m : its.mechanisms()) all.add('"' + m.name() + '"');
        return "Your robot has no mechanism called \"" + name + "\". "
                + (all.isEmpty() ? "It has none at all." : "It has " + Words.list(all, " and ") + ".")
                + (its instanceof BlocksRobot ? " Add it to your program \"" + ((BlocksRobot) its).program()
                        + "\" with a block such as lodestar.MyRobot.lift, and press INIT for that once." : "");
    }

    static Mechanism find(String name, LodestarRobot its) {
        List<String> asked = Arrays.asList(BlocksRobot.names(name.toLowerCase(Locale.US)));
        Mechanism itsKind = null;
        int ofKind = 0;
        for (Mechanism m : its.mechanisms()) {
            if (motors(m).containsAll(asked)) return m;
            if (!asked.contains(kind(m))) continue;
            itsKind = m;
            ofKind++;
        }
        return ofKind == 1 ? itsKind : null;
    }

    /** Its name and those of its motors, in lower case. */
    private static List<String> motors(Mechanism m) {
        List<String> all = new ArrayList<>();
        all.add(m.name().toLowerCase(Locale.US));
        String[] motors = m instanceof Flywheel ? ((Flywheel) m).motorNames() : m instanceof PositionMotor ? ((PositionMotor) m).motorNames()
                : new String[0];
        for (String each : motors) all.add(each.toLowerCase(Locale.US));
        return all;
    }

    private static String kind(Mechanism m) {
        return m instanceof Flywheel ? "launcher" : m instanceof PositionMotor ? ((PositionMotor) m).shape() : "";
    }
}
