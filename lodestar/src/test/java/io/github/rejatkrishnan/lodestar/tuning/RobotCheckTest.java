package io.github.rejatkrishnan.lodestar.tuning;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.PlainRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.Devices;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.Mechanism;
import io.github.rejatkrishnan.lodestar.mechanism.PositionMotor;
import io.github.rejatkrishnan.lodestar.mechanism.Positions;
import io.github.rejatkrishnan.lodestar.mechanism.Roller;
import io.github.rejatkrishnan.lodestar.mechanism.Sensor;
import io.github.rejatkrishnan.lodestar.mechanism.TuningConsole;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.sim.SimMotor;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.function.DoubleSupplier;
import org.junit.Before;
import org.junit.Test;

/** Somebody checks a robot whose cables are loose, or in the wrong ports. They do what the screen says, and answer what they see. */
public class RobotCheckTest {
    private static final double LOOP = 0.010;
    private static final String[] WHEELS = {"front left", "front right", "back left", "back right"}, SIDES = {"left", "right"};

    private final SimConfig config = new SimConfig();
    private final SimHardware hub = new SimHardware(config, 4);
    private final List<String> screens = new ArrayList<>();
    private LodestarRobot robot;
    private RobotCheck check;
    private int buzzes;
    private boolean hasGyro = true;

    // What the person does
    private String screen = "";
    private double pressedAt, titleAt;
    private String title = "";
    private boolean allTurned = true; // the wheels, as they should
    private boolean careless; // says that they did, without having looked
    private int loose = -1; // a wheel that doesn't turn along with its motor
    private boolean seesOnlyIts; // the wheel that the screen names
    private boolean twoMotors; // drive the robot, one for each side
    private boolean turnsBoth; // odometry wheels
    private String leavesOut = "nothing", broken = "nothing"; // parts of the robot
    private Runnable repairs, moves, afterTheFloor; // what they do when something is wrong, while they move the cables, and when it needs a stand
    private String when; // this shows
    private Runnable happens; // something, and nobody has done it on purpose
    private double fastest; // turns per second of a drive wheel

    private static class Robot extends LodestarRobot {
        Robot() {
            motors("fl", "fr", "bl", "br");
            pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            game(new Biobuzz());
            hideDashboard();
        }
    }

    @Before
    public void putOnAStand() {
        TestRobot.restartApp();
        config.onWheels = 0;
        hub.saveCalibration(TestRobot.tunedOnce());
    }

    // ---- The person ------------------------------------------------------------------------------------------

    private double now() {
        return hub.clock().seconds();
    }

    private boolean says(String words) {
        return screen.contains(words);
    }

    /** The wheel that this line is about. If one motor turns both wheels on a side, that is the one in front. */
    private int wheelIn(String line) {
        for (int i = 0; i < 4; i++) if (line.toLowerCase().contains(WHEELS[i])) return i;
        for (int i = 0; i < 2; i++) if (line.toLowerCase().contains(SIDES[i])) return i;
        throw new AssertionError(line);
    }

    /** With a belt, both wheels on a side turn, and that is fine. */
    private boolean mayTurn(int wheel, int other) {
        return wheel == other || (config.belts || twoMotors) && wheel % 2 == other % 2;
    }

    private double turns(int wheel) {
        return wheel == loose ? 0 : hub.sim.turnsPerSecond(wheel);
    }

    /** Somebody looks at a wheel that should turn forward or backward, as the screen says, or either way. */
    private boolean turnsAlone(int wheel) {
        for (int i = 0; i < 4; i++) if (!mayTurn(wheel, i) && Math.abs(turns(i)) > 0.3) return false;
        double turns = turns(wheel);
        return (says("FORWARD") ? turns : says("backward") ? -turns : Math.abs(turns)) > 0.3;
    }

    /** They look at the screen, and do what it says. */
    private TuningConsole.Keys looksAt(String... lines) {
        screen = String.join("\n", lines);
        if (screens.isEmpty() || !screens.get(screens.size() - 1).equals(screen)) screens.add(screen);
        String its = lines[0] + (lines.length > 2 ? lines[2] : "");
        if (!its.equals(title)) titleAt = now();
        title = its;
        double read = now() - titleAt; // for so many seconds
        TuningConsole.Keys k = new TuningConsole.Keys();

        if (when != null && says(when)) {
            when = null;
            happens.run();
        }
        for (int i = 0; i < 4; i++) fastest = Math.max(fastest, Math.abs(hub.sim.turnsPerSecond(i)));
        if (says("Now: ") && read > 0.35 && read < 0.5) allTurned &= turnsAlone(wheelIn(lines[2]));
        if (says("Turn the FORWARD") || says("Turn the LEFT")) hub.pods.turnByHand(0, 0.04);
        if (says("Turn the RIGHT")) hub.pods.turnByHand(1, 0.04);
        if (says("Turn the SIDEWAYS") || says("Turn the FORWARD") && turnsBoth) hub.pods.turnByHand(2, 0.06);
        if (says("Move each cable") && says("A: done") && moves != null) {
            moves.run();
            moves = null;
        }
        if (says("A: go on") && read > 0.35) for (int i = 0; i < 4; i++) assertEquals("It turns while it asks.", 0, hub.sim.turnsPerSecond(i), 0.01);
        if (read < 0.4 || now() - pressedAt < 0.4) return k;
        if (says("Hold something") || says("Take away")) hub.simSensor(lines[0].toLowerCase()).covered = says("Hold something");

        if (leavesOut.isEmpty() && says("B: leave this out")) k.no = true;
        else if (says("A: go") && says("B: leave this out")) k.no = !(k.yes = !lines[0].contains(leavesOut));
        else if (says("Did all four wheels") || says("Did both sides")) k.no = !(k.yes = allTurned || careless);
        else if (says("Now only the")) answersFor(wheelIn(lines[2]), k);
        else if (says("stands on the floor")) {
            k.no = afterTheFloor == null;
            k.yes = !k.no;
            if (k.yes) afterTheFloor.run();
        } else if (says("nothing counts") || says("always says the same")) k.yes = read > 1.5;
        else if (says("Did you turn")) k.yes = true;
        else if (says("A: done")) k.yes = read > 5;
        else if (says("Did it")) k.no = !(k.yes = !lines[0].contains(broken));
        else if (says("B: check it once more") && repairs != null) {
            repairs.run();
            repairs = null;
            k.no = true;
        } else if (says("A: go on") || says("A: yes")) k.yes = true;
        if (k.yes || k.no || k.down || k.left || k.right) pressedAt = now();
        if (says("Did all four wheels") || says("Did both sides")) allTurned = true;
        return k;
    }

    private void answersFor(int wheel, TuningConsole.Keys k) {
        for (int i = 0; i < 4; i++) k.right |= !mayTurn(wheel, i) && !seesOnlyIts && Math.abs(turns(i)) > 0.3;
        k.yes = !k.right && turns(wheel) > 0.3;
        k.down = !k.right && turns(wheel) < -0.3;
        k.left = !k.right && !k.yes && !k.down;
    }

    private TuningConsole running(Runnable loop) {
        return new TuningConsole() {
            @Override
            public Keys loop(String... lines) {
                loop.run();
                hub.advance(LOOP);
                if (now() > 400) throw new AssertionError("It never ends:\n" + screen);
                return looksAt(lines);
            }

            @Override
            public double seconds() {
                return now();
            }
        };
    }

    private RobotHardware hardware() {
        RobotHardware all = TestRobot.notSimulated(hub);
        if (hasGyro) return all;
        DoubleSupplier silent = () -> Double.NaN;
        return (RobotHardware) Proxy.newProxyInstance(RobotCheckTest.class.getClassLoader(), new Class<?>[] {RobotHardware.class},
                (proxy, method, args) -> method.getName().equals("gyro") ? silent : method.invoke(all, args));
    }

    private List<String> init(LodestarRobot its) {
        robot = its;
        robot.connect(hardware());
        check = new RobotCheck(robot, this::running, () -> buzzes++);
        List<String> lines = Collections.emptyList();
        for (int i = 0; i < 300; i++) {
            robot.loopBeforeStart(true);
            hub.advance(LOOP);
            lines = check.before();
        }
        return lines;
    }

    /** Checks a robot from beginning to end, and returns what there is to fix. */
    private List<String> check(LodestarRobot its) {
        init(its);
        robot.started(false);
        check.run();
        hub.advance(0.5);
        for (int i = 0; i < 4; i++) assertEquals("still turning", 0, hub.sim.turnsPerSecond(i), 0.01);
        robot.close();
        return check.toFix();
    }

    private void finds(String... problems) {
        assertEquals(Arrays.asList(problems), check(new Robot()));
    }

    // ---- Drive wheels ------------------------------------------------------------------------------------------

    @Test
    public void saysThatAllIsWell() {
        double began = now();
        finds();
        assertEquals(String.join("\n", check.result()), "ALL IS WELL", check.result()[0]);
        assertTrue(now() - began + " seconds", now() - began < 30);
        assertEquals(0, buzzes);
    }

    @Test
    public void findsAMotorWithoutPower() {
        hub.motorCables[2] = false;
        finds("The back left drive motor (\"bl\") does nothing. Check its cable.");
    }

    @Test
    public void findsAnEncoderThatDoesNotCount() {
        hub.encoderCables[1] = -1;
        finds("The encoder of the front right drive motor (\"fr\") doesn't count. Check its thin cable.");
    }

    @Test
    public void findsExchangedEncoderCables() {
        hub.encoderCables = new int[] {0, 3, 2, 1};
        finds("The front right drive motor (\"fr\") and the back right drive motor (\"br\") have each other's thin encoder cables. Exchange them.");
    }

    @Test
    public void findsExchangedMotorCables() {
        hub.motorNames = new int[] {1, 0, 2, 3};
        hub.encoderCables = new int[] {1, 0, 2, 3};
        finds("The front left drive motor (\"fl\") and the front right drive motor (\"fr\") have each other's cables. Exchange them.");
    }

    /** Maybe only while it turns one way. */
    @Test
    public void findsAWheelThatRubs() {
        for (String way : new String[] {"both", "forward", "backward"}) {
            config.rubs[3] = way.equals("backward") ? 0 : 0.35;
            when = "Now: back right, backward";
            happens = () -> config.rubs[3] = way.equals("forward") ? 0 : 0.35;
            List<String> found = check(new Robot());
            assertEquals(way + found, 1, found.size());
            assertTrue(way + found, found.get(0).matches("The back right wheel turns only [3-6]\\d% as fast as the others\\. Something rubs.*"));
        }
    }

    /** Then it also gets more power while somebody looks at it once more. */
    @Test
    public void findsAWheelThatHardlyTurns() {
        config.rubs[0] = 0.8;
        finds("The front left wheel hardly turns. Something rubs there, or its motor is worn out.");
    }

    /** Some motors roll on for a while when they have no power. */
    @Test
    public void waitsForWheelsThatRollOn() {
        config.floatAtZero = true;
        config.gearFriction = 0.02;
        config.gearLoss = 0;
        finds();
        assertFalse(screens.toString(), screens.stream().anyMatch(each -> each.contains("stands on the floor")));
    }

    @Test
    public void findsABlockedWheel() {
        config.rubs[0] = 5;
        finds("Something blocks the front left wheel. Its motor pushes, but can't turn it.");
    }

    @Test
    public void findsAWheelThatIsLooseOnItsShaft() {
        loose = 1;
        finds("The front right drive motor (\"fr\") turns, but its wheel doesn't. Tighten the screws that hold it.");
    }

    @Test
    public void findsAMotorThatTurnsTheWrongWay() {
        hub.motorsBackward[2] ^= true;
        hub.encodersBackward[2] ^= true; // it still counts the same way as its wheel turns
        finds("The back left drive motor (\"bl\") turns the wrong way. Exchange the red and the black wire of its cable, or run \"Lodestar 1: Auto"
                + " Tune\" again.");
    }

    /** Whoever watches four wheels may overlook one of them. Then the check looks at it once more. */
    @Test
    public void looksOnceMoreAtAWheelThatSomebodyHasOverlooked() {
        careless = true;
        findsExchangedMotorCables();
        hub.motorNames = new int[] {0, 1, 2, 3};
        findsExchangedEncoderCables();
        hub.encoderCables = new int[] {0, 1, 2, 3};
        findsAMotorThatTurnsTheWrongWay();
    }

    /** They only look at the wheel that should turn. */
    @Test
    public void knowsBetterThanWhoeverDoesNotSeeAnotherWheel() {
        seesOnlyIts = true;
        findsExchangedMotorCables();
    }

    /** Such as after somebody has put in a motor of another kind. */
    @Test
    public void findsAnEncoderThatCountsTheOtherWay() {
        hub.encodersBackward[1] ^= true;
        for (int i = 0; i < 2; i++, careless = true) {
            finds("The encoder of the front right drive motor (\"fr\") counts the other way than when the robot was tuned. Run \"Lodestar 1: Auto"
                    + " Tune\" again.");
        }
    }

    /** Three wheels that turn a little harder than the fourth don't rub. */
    @Test
    public void doesNotMindOneWheelThatTurnsMoreEasily() {
        for (int i = 0; i < 4; i++) config.rubs[i] = i == 1 ? -0.1 : 0.15;
        finds();
    }

    /** One wheel would push the robot around there, maybe off a table. The gyro feels that, and the encoders of the other wheels count. */
    @Test
    public void asksForAStand() {
        hub.saveCalibration(RobotCalibration.untuned());
        config.mass = 19;
        for (String by : new String[] {"both", "the gyro", "the encoders", "both, but it is hard to push", "the encoders, but it is hard to push"}) {
            hasGyro = !by.contains("the encoders");
            Arrays.setAll(hub.encoderCables, i -> by.contains("the gyro") ? -1 : i);
            config.gearFriction = by.contains("hard") ? 0.4 : 0.14;
            config.onWheels = 1;
            afterTheFloor = () -> config.onWheels = 0;
            screens.clear();
            Pose from = hub.truePose();
            finds();
            assertTrue(by + screens, screens.stream().anyMatch(each -> each.contains("stands on the floor")));
            double moved = hub.truePose().distanceTo(from);
            assertTrue(by + ": " + moved + " in", moved < 1);
        }
    }

    /** It slips off its box while its third wheel turns. After that, the first two turn once more. */
    @Test
    public void beginsAnewOnceItStandsOnSomething() {
        when = "Now: back left, FORWARD";
        happens = () -> config.onWheels = 1;
        afterTheFloor = () -> config.onWheels = 0;
        finds();
        assertTrue(screens.toString(), screens.stream().anyMatch(each -> each.contains("stands on the floor")));
    }

    @Test
    public void leavesTheWheelsOutOnTheFloor() {
        config.onWheels = 1;
        finds();
        assertTrue(String.join("\n", check.result()), check.result()[3].contains("Left out: drive wheels (the robot stood on the floor)."));
    }

    // ---- Plain wheels ------------------------------------------------------------------------------------------------

    private static final class TwoMotors extends LodestarRobot {
        TwoMotors() {
            tank("left", "right");
            driveEncoders();
            hideDashboard();
        }
    }

    /** Puts a robot with plain wheels on the stand: with two motors, with four of them, or with four and a belt on each side. */
    private LodestarRobot plain(String kind) {
        twoMotors = kind.equals("two motors");
        config.plainWheels = true;
        config.belts = kind.equals("belts");
        hub.saveCalibration(twoMotors ? RobotCalibration.untuned() : PlainRobot.tunedOnce());
        return twoMotors ? new TwoMotors() : new PlainRobot();
    }

    private void finds(String kind, String problem) {
        assertEquals(kind, problem.isEmpty() ? Collections.emptyList() : Collections.singletonList(problem), check(plain(kind)));
    }

    @Test
    public void checksEachSideOfARobotWithTwoMotors() {
        finds("two motors", "");
        says("Fine: drive wheels (both sides turn), odometry (goes by the drive wheels).", 2);
        assertTrue(screens.toString(), screens.stream().anyMatch(each -> each.contains("The left side turns, and then the right one.")));
        assertFalse(screens.toString(), screens.stream().anyMatch(each -> each.contains("four") || each.contains("front left")));
        finds("four motors", "");
        finds("belts", "");
        says("Fine: drive wheels (all four turn)", 2);
    }

    @Test
    public void findsWhatIsWrongWithASide() {
        hub.motorCables[1] = false;
        finds("two motors", "The right drive motor (\"right\") does nothing. Check its cable.");
        hub.motorCables[1] = true;
        hub.encoderCables[0] = -1;
        finds("two motors", "The encoder of the left drive motor (\"left\") doesn't count. Check its thin cable.");
        hub.encoderCables[0] = 0;
        config.rubs[1] = config.rubs[3] = 5;
        finds("two motors", "Something blocks the right side. Its motor pushes, but can't turn it.");
        config.rubs[1] = config.rubs[3] = 0;
        hub.motorNames = new int[] {1, 0, 2, 3};
        hub.encoderCables = new int[] {1, 0, 2, 3};
        finds("two motors", "The left drive motor (\"left\") and the right drive motor (\"right\") have each other's cables. Exchange them.");
    }

    @Test
    public void knowsWhichWayASideShouldTurn() {
        LodestarRobot its = plain("two motors");
        SimConfig same = PlainRobot.config();
        hub.saveCalibration(TestRobot.tune(new TwoMotors(), new SimHardware(same, 4)).result());
        assertEquals(Collections.emptyList(), check(its));
        assertTrue(screens.toString(), screens.stream().anyMatch(each -> each.contains("Now: left, FORWARD")));
        config.rubs[1] = 0.3;
        List<String> found = check(new TwoMotors());
        assertEquals(found.toString(), 1, found.size());
        assertTrue(found.toString(), found.get(0).matches("The right side turns only [3-6]\\d% as fast as the other\\. Something rubs there.*"));
        config.rubs[1] = 0;
        hub.motorsBackward[0] ^= true;
        hub.encodersBackward[0] ^= true;
        assertEquals(Collections.singletonList("The left drive motor (\"left\") turns the wrong way. Exchange the red and the black wire of its cable,"
                + " or run \"Lodestar 1: Auto Tune\" again."), check(new TwoMotors()));
    }

    /** Its motor turns the wheel behind it, too. So all that is missing is the encoder. */
    @Test
    public void findsAnEncoderOnABelt() {
        hub.encoderCables[1] = -1;
        finds("belts", "The encoder of the front right drive motor (\"fr\") doesn't count. Check its thin cable.");
        finds("four motors", "The encoder of the front right drive motor (\"fr\") doesn't count. Check its thin cable.");
    }

    /** The other motor on that side turns both wheels, but this one only rolls along. */
    @Test
    public void findsAMotorThatABeltTurnsAlong() {
        hub.motorCables[2] = false;
        finds("belts", "The back left drive motor (\"bl\") does nothing. Check its cable.");
        finds("four motors", "The back left drive motor (\"bl\") does nothing. Check its cable.");
    }

    // ---- Odometry and cameras --------------------------------------------------------------------------------------

    private void says(String expected, int line) {
        String all = String.join("\n", check.result());
        assertTrue(all, all.split("\n")[line].contains(expected));
    }

    @Test
    public void findsAnOdometryWheelThatDoesNotCount() {
        hub.pods.strafeRolls = 0;
        finds("The sideways odometry wheel does not count. Check its cable.");
    }

    @Test
    public void findsExchangedOdometryCables() {
        hub.pods.cables[0] = 2;
        hub.pods.cables[2] = 0;
        finds("The forward and the sideways odometry wheel have each other's cables. Exchange them.");
    }

    /** Whoever turns one of them may touch the other, too. */
    @Test
    public void doesNotMindIfBothOdometryWheelsTurn() {
        turnsBoth = true;
        finds();
        assertFalse(screens.toString(), screens.stream().anyMatch(each -> each.contains("Did you turn")));
    }

    @Test
    public void findsOdometryThatDoesNotAnswer() {
        hub.loseOdometry(1000);
        finds("The odometry does not answer. Check its cable.");
    }

    @Test
    public void triesEachOfThreeWheels() {
        hub.pods.cables[0] = 1;
        hub.pods.cables[1] = 0;
        hub.saveCalibration(RobotCalibration.untuned());
        assertEquals(Collections.singletonList("The left and the right odometry wheel have each other's cables. Exchange them."),
                check(new TestRobot(true, false)));
        says("Fine: drive wheels (all four turn), cables (keep their contact).", 4);
        says("Lodestar 1: Auto Tune", 5);
    }

    private static final class ByDriveWheels extends LodestarRobot {
        ByDriveWheels() {
            motors("fl", "fr", "bl", "br");
            driveEncoders();
            hideDashboard();
        }
    }

    @Test
    public void needsTheEncodersIfTheOdometryGoesByThem() {
        hub.saveCalibration(RobotCalibration.untuned());
        assertEquals(Collections.emptyList(), check(new ByDriveWheels()));
        says("Fine: drive wheels (all four turn), odometry (goes by the drive wheels).", 2);
        Arrays.fill(hub.encoderCables, -1);
        assertEquals(Collections.singletonList("The encoders of the drive motors don't count, and the odometry goes by them."
                + " Check their thin cables."),
                check(new ByDriveWheels()));
    }

    /** Many robots with odometry wheels don't have them plugged in. */
    @Test
    public void getsAlongWithoutEncoders() {
        Arrays.fill(hub.encoderCables, -1);
        finds("The encoders of the drive motors don't count. They did when the robot was tuned. Check their thin cables.");
        hub.saveCalibration(RobotCalibration.untuned());
        screens.clear();
        fastest = 0;
        finds();
        says("The encoders of the drive motors are not plugged in.", 4);
        // Somebody has seen all four turn. That is enough, and nothing has held them.
        assertFalse(screens.toString(), screens.stream().anyMatch(each -> each.contains("Now only the")));
        assertTrue(fastest + " turns per second", fastest > 1.5 && fastest < 1.8);
    }

    private static final class WithCamera extends Robot {
        WithCamera() {
            webcam("Webcam 1", CameraMount.at(7, 0, 9).pitchUp(40));
        }
    }

    @Test
    public void countsPictures() {
        List<String> lines = init(new WithCamera());
        assertTrue(lines.toString(), lines.toString().matches(".*Webcam 1: 2[4-6] pictures per second.*"));
        double newest = hub.cameras().get(0).lastPicture();
        assertTrue(newest + " at " + now(), newest <= now() && newest > now() - 0.05);
        assertEquals(Collections.emptyList(), check(new WithCamera()));
        says(" pictures per second)", 2);
    }

    @Test
    public void findsACameraWithoutPictures() {
        robot = new WithCamera();
        robot.connect(TestRobot.notSimulated(hub));
        hub.cameras().get(0).sends = false;
        check = new RobotCheck(robot, this::running, () -> buzzes++);
        robot.started(false);
        check.run();
        assertEquals(Collections.singletonList("\"Webcam 1\" sends no pictures. Check its cable, and then press INIT again."), check.toFix());
        robot.close();
    }

    // ---- Mechanisms --------------------------------------------------------------------------------------------------

    private static final class WithMechanisms extends Robot {
        final Flywheel launcher = add(new Flywheel("launcher", "launcher2").shot(30, 2600).shot(60, 3000));
        final Roller intake = add(new Roller("intake", "intake2"));
        final Positions claw = add(new Positions("claw").at("closed", 0.6).at("open", 0.2).startAt("closed"));
        final PositionMotor lift = add(PositionMotor.lift("lift").ticksPerUnit(100).limits(0, 20));
        final Sensor beam = add(new Sensor("beam"));
    }

    /** What tuning the launcher has found once. */
    private static final Map<Boolean, Map<String, Double>> LAUNCHERS = new HashMap<>(); // tuned, with a wheel for each motor or not
    private boolean twoWheels, pulses;

    /** @param tuned its launcher */
    private List<String> withMechanisms(boolean tuned, Runnable breaks) {
        robot = new WithMechanisms();
        Map<String, Double> launcher = LAUNCHERS.get(twoWheels);
        if (tuned && launcher != null) hub.saveCalibration(TestRobot.tunedOnce().withMechanism("launcher", launcher));
        robot.connect(TestRobot.notSimulated(hub));
        hub.simMotor("launcher").timeConstant = hub.simMotor("launcher2").timeConstant = 0.6;
        if (!twoWheels) hub.simMotor("launcher2").joinShaft(hub.simMotor("launcher"), false);
        hub.simMotor("lift").lowestTicks = 0;
        hub.simMotor("lift").highestTicks = 2100;
        if (tuned && launcher == null) {
            LAUNCHERS.put(twoWheels, ((WithMechanisms) robot).launcher.doTune(new TuningConsole() {
                @Override
                public Keys loop(String... lines) {
                    robot.loop();
                    hub.advance(LOOP);
                    Keys k = new Keys();
                    k.yes = (int) (now() * 2) % 2 == 0;
                    return k;
                }

                @Override
                public double seconds() {
                    return now();
                }
            }));
            robot.close();
            return withMechanisms(true, breaks);
        }
        hub.simMotor("launcher").moveTo(0); // it has long stopped since then
        for (String each : new String[] {"launcher", "launcher2", "intake", "intake2", "lift"}) hub.simMotor(each).measuresPulses = pulses;
        breaks.run();
        return check(robot);
    }

    @Test
    public void triesEachMechanism() {
        assertEquals(Collections.emptyList(), withMechanisms(true, () -> {}));
        for (String each : new String[] {"launcher (3000 RPM after ", "intake (turns in and out)", "claw (goes to closed and open)",
                "lift (goes from 0.0 to 3.0 and back)", "beam (sees what is in front of it)"}) says(each, 2);
        String all = screens.toString();
        assertTrue(all, all.indexOf("INTAKE\n\nIt turns IN") < all.indexOf("INTAKE\n\nIt turns OUT"));
        // Each of them is ready for the match again.
        assertEquals(0, hub.simMotor("lift").truePosition(), 20);
        assertEquals(0.6, hub.simServo("claw").signal(), 0);
        for (String each : new String[] {"launcher", "intake", "lift"}) assertEquals(each, 0, hub.simMotor(each).trueSpeed(), 20);
    }

    @Test
    public void findsALauncherWithoutEncoder() {
        assertEquals("[launcher's encoder does not count. Check its cable. Until then Lodestar only knows its speed from the motor's power.]",
                withMechanisms(true, () -> hub.simMotor("launcher").encoderOff = true).toString());
    }

    @Test
    public void findsALauncherWithoutPower() {
        assertEquals("[launcher's motor gets no power. Check its cable.]", withMechanisms(true, () -> {
            hub.simMotor("launcher").powerOff = hub.simMotor("launcher2").powerOff = true;
        }).toString());
    }

    @Test
    public void findsAMotorThatDoesNotHelp() {
        for (String each : new String[] {"launcher", "launcher2", "launcher", "launcher2"}) {
            String found = withMechanisms(true, () -> hub.simMotor(each).powerOff = true).toString();
            assertEquals("[launcher's motor \"" + each + "\" gets no power. Check its cable.]", found);
            hub.simMotor(each).powerOff = false;
            pulses |= each.equals("launcher2");
        }
    }

    @Test
    public void findsAMotorThatPushesAgainstTheOther() {
        for (String name : new String[] {"launcher", "launcher2"}) {
            SimMotor[] motor = new SimMotor[1];
            String found = withMechanisms(true, () -> {
                hub.simMotor("launcher").friction = 0.003;
                hub.simMotor("launcher").setPower(0.4); // it still turns when it has to show what each of them does
                hub.advance(1);
                hub.simMotor("launcher").setPower(0);
                motor[0] = hub.simMotor(name);
                motor[0].mountedBackward ^= true;
                motor[0].countsBackward ^= true; // its encoder still sits on the same shaft
            }).toString();
            assertTrue(found, found.startsWith("[launcher's motor \"" + name + "\" pushes against the others. Exchange the red and the black wire"));
            motor[0].mountedBackward ^= true;
            motor[0].countsBackward ^= true;
        }
    }

    /** The first one's encoder doesn't count when the second one turns its own wheel. */
    @Test
    public void knowsLaunchersWithTwoWheels() {
        twoWheels = true;
        assertEquals(Collections.emptyList(), withMechanisms(true, () -> hub.simMotor("launcher").friction = 0.08)); // so it soon stands still
        String found = withMechanisms(true, () -> hub.simMotor("launcher2").powerOff = true).toString();
        assertEquals("[launcher's motor \"launcher2\" gets no power. Check its cable.]", found);
    }

    /** As after a program that has launched right before. */
    @Test
    public void waitsForALauncherThatStillTurns() {
        assertEquals(Collections.emptyList(), withMechanisms(true, () -> {
            SimMotor motor = hub.simMotor("launcher");
            motor.setPower(0.4);
            hub.advance(1);
            motor.setPower(0);
            motor.friction = 0.003; // it rolls for a while
        }));
        long stopping = screens.stream().filter(each -> each.contains("LAUNCHER\n\nStopping")).count();
        assertTrue(stopping + " screens", stopping > 50);
        assertEquals(0, hub.simMotor("launcher").trueSpeed(), 50); // so it has braked at the end, too
    }

    /** One with a weak motor, or with a battery that has seen better days. */
    @Test
    public void findsALauncherThatTakesLonger() {
        String found = withMechanisms(true, () -> hub.simMotor("launcher").timeConstant *= 4).toString();
        assertTrue(found, found.matches("\\[launcher takes \\d\\.\\d s to 3000 RPM\\. It took about 0\\.\\d s when it was tuned\\."
                + " Is the battery weak, .*"));
    }

    /** It is slower than Lodestar guesses. But nobody has measured it, so nobody can say that something is wrong. */
    @Test
    public void doesNotCompareAnUntunedLauncher() {
        assertEquals(Collections.emptyList(), withMechanisms(false, () -> {
            hub.simMotor("launcher").timeConstant = 2;
            hub.simMotor("launcher").friction = 0.2;
        }));
        says("launcher (3000 RPM after ", 2);
    }

    @Test
    public void findsALauncherWhoseEncoderCountsDown() {
        String found = withMechanisms(true, () -> hub.simMotor("launcher").countsBackward ^= true).toString();
        assertTrue(found, found.startsWith("[launcher's encoder counts down when its motor pushes up"));
    }

    /** Then its motor would go on with whatever it has heard last. */
    @Test
    public void stopsALauncherWhoseHubFails() {
        hub.expansionHub.plugIn("launcher", "launcher2");
        when = "Only motor \"launcher2\"";
        happens = () -> hub.expansionHub.loseCable(0.3);
        List<String> found = withMechanisms(true, () -> hub.simMotor("launcher").friction = 0.003);
        assertEquals(found.toString(), 1, found.size());
        assertTrue(found.toString(), found.get(0).startsWith("Expansion Hub 2 "));
        assertEquals(0, hub.simMotor("launcher").trueSpeed(), 50);
    }

    @Test
    public void findsALauncherThatRubs() {
        String found = withMechanisms(true, () -> hub.simMotor("launcher").friction = 0.25).toString();
        assertTrue(found, found.matches("\\[launcher needs \\d\\.\\d V to keep 3000 RPM\\. It needed 6\\.\\d V when it was tuned\\."
                + " Does something rub\\?\\]"));
    }

    @Test
    public void findsALauncherThatIsTooSlow() {
        String found = withMechanisms(true, () -> hub.simMotor("launcher").friction = 0.6).toString();
        assertTrue(found, found.matches("\\[launcher only gets to \\d+ of 3000 RPM\\. Does it turn freely, and is the battery full\\?\\]"));
    }

    @Test
    public void findsARollerThatDoesNotTurn() {
        for (String each : new String[] {"intake", "intake2"}) {
            pulses = !pulses;
            String found = withMechanisms(true, () -> hub.simMotor(each).powerOff = true).toString();
            assertEquals("[intake's motor \"" + each + "\" gets no power. Check its cable.]", found);
            hub.simMotor(each).powerOff = false;
        }
        broken = "INTAKE";
        String found = withMechanisms(true, () -> {}).toString();
        assertTrue(found, found.startsWith("[intake doesn't turn as it should. Check the cable of \"intake\" and \"intake2\","));
    }

    @Test
    public void findsAServoThatDoesNotMove() {
        broken = "CLAW";
        String found = withMechanisms(true, () -> {}).toString();
        assertTrue(found, found.startsWith("[claw doesn't go where it should. Check the cable of its servo"));
    }

    @Test
    public void findsALiftThatIsStuck() {
        boolean[] givesUp = {false};
        when = "Hold something"; // before the sensor, which comes after the lift
        happens = () -> givesUp[0] = ((WithMechanisms) robot).lift.atGoal();
        String found = withMechanisms(true, () -> hub.simMotor("lift").highestTicks = 120).toString();
        assertTrue(found, found.startsWith("[lift should go to 3.0, but it stays at 1."));
        assertTrue("It has to stay where it is, and not go on pushing.", givesUp[0]);
        found = withMechanisms(true, () -> hub.simMotor("lift").encoderOff = true).toString();
        assertTrue(found, found.startsWith("[lift's encoder does not count. Check its cable."));
        found = withMechanisms(true, () -> hub.simMotor("lift").powerOff = true).toString();
        assertTrue(found, found.startsWith("[lift's motor gets no power. Check its cable."));
    }

    /** It has no room above it there. And a turret without an end may have wires that must not turn around. */
    @Test
    public void knowsWhereThereIsRoom() {
        assertEquals(Collections.emptyList(), check(new Robot() {
            {
                add(PositionMotor.lift("lift").ticksPerUnit(100).limits(0, 20).startsAt(20));
                add(PositionMotor.turret("turret").ticksPerUnit(10));
            }
        }));
        says("lift (goes from 20.0 to 17.0 and back)", 2);
        says("Left out: turret (it has no limits).", 3);
        assertEquals(0, hub.simMotor("turret").truePosition(), 1);
    }

    @Test
    public void findsMotorsThatLiftAgainstEachOther() {
        check(new Robot() {
            {
                add(PositionMotor.lift("lift", "lift2").ticksPerUnit(100).limits(0, 20));
                add(new Mechanism("cables") { // that somebody has exchanged
                    @Override
                    protected void connect(Devices devices) {
                        hub.simMotor("lift2").joinShaft(hub.simMotor("lift"), true);
                    }
                });
            }
        });
        assertEquals(check.toFix().toString(), 1, check.toFix().size());
        assertTrue(check.toFix().toString(), check.toFix().get(0).endsWith("Does something block it, or do its motors push against each other?"));
    }

    @Test
    public void findsASensorThatIsUnplugged() {
        assertEquals("[beam always sees nothing. Check its cable, and that it is plugged into the port of its name.]",
                withMechanisms(true, () -> hub.simSensor("beam").unplugged = true).toString());
    }

    /** Nobody has said how it could be checked, or the team has. */
    @Test
    public void asksTheTeamsOwnMechanisms() {
        check(new Robot() {
            {
                add(new Mechanism("hopper") {
                    @Override
                    protected void connect(Devices devices) {}
                });
                add(new Mechanism("hook") {
                    @Override
                    protected void connect(Devices devices) {}

                    @Override
                    protected String check(TuningConsole console) {
                        console.announce("HOOK", "It goes out and in.");
                        return "goes out and in";
                    }
                });
                add(PositionMotor.lift("lift"));
            }
        });
        says("hook (goes out and in)", 2);
        says("Left out: hopper (nobody has said how), lift (nobody has tuned it yet).", 3);
    }

    // ---- What somebody may do ------------------------------------------------------------------------------------------

    /** It has more to say than what a part of the check has found, such as something that a team's own mechanism has noticed. */
    @Test
    public void listsWhatTheRobotItselfSays() {
        hub.pods.forwardRolls = 0;
        check(new Robot() {
            {
                add(new Mechanism("hopper") {
                    @Override
                    protected void connect(Devices devices) {}

                    @Override
                    public String problem() {
                        return "The hopper is full.";
                    }
                });
            }
        });
        assertEquals("[The forward odometry wheel does not count. Check its cable., The hopper is full.]", check.toFix().toString());
    }

    @Test
    public void leavesOutWhatNobodyWantsToCheck() {
        leavesOut = "LAUNCHER";
        double[] before = new double[1];
        assertEquals(Collections.emptyList(), withMechanisms(true, () -> before[0] = hub.simMotor("launcher").truePosition()));
        says("ALL IS WELL, as far as we have looked", 0);
        says("Left out: launcher.", 3);
        assertEquals(before[0], hub.simMotor("launcher").truePosition(), 1);
    }

    /** B, again and again. */
    @Test
    public void checksNothingIfNobodyWantsIt() {
        leavesOut = ""; // that is in every title
        assertEquals(Collections.emptyList(), withMechanisms(true, () -> {}));
        says("NOTHING IS CHECKED", 0);
        says("Left out: drive wheels, odometry, launcher, intake, claw, lift, beam, cables.", 2);
        assertEquals(0, hub.simMotor("lift").truePosition(), 1);
    }

    @Test
    public void checksOnceMoreAfterARepair() {
        hub.motorCables[2] = false;
        repairs = () -> hub.motorCables[2] = true;
        finds();
        assertTrue(screens.toString(), screens.stream().anyMatch(each -> each.contains("(\"bl\") does nothing")));
        says("ALL IS WELL", 0);
        repairs = () -> hub.simMotor("launcher").powerOff = hub.simMotor("launcher2").powerOff = false;
        assertEquals(Collections.emptyList(), withMechanisms(true, () -> {
            hub.simMotor("launcher").powerOff = hub.simMotor("launcher2").powerOff = true;
        }));
        for (String each : new String[] {"launcher", "lift"}) {
            SimMotor motor = hub.simMotor(each);
            repairs = () -> motor.encoderOff = false;
            assertEquals(Collections.emptyList(), withMechanisms(true, () -> motor.encoderOff = true));
            repairs = () -> motor.countsBackward ^= true;
            assertEquals(Collections.emptyList(), withMechanisms(true, () -> motor.countsBackward ^= true));
        }
        assertEquals("Its last page has nothing to fix.", null, repairs);
    }

    @Test
    public void listsEverythingThatIsWrong() {
        hub.motorCables[0] = false;
        hub.encoderCables[3] = -1;
        hub.pods.forwardRolls = 0;
        assertEquals(3, check(new Robot()).size());
        says("3 THINGS TO FIX", 0);
        says("1. The front left drive motor (\"fl\") does nothing. Check its cable.", 2);
        says("2. The encoder of the back right drive motor (\"br\") doesn't count. Check its thin cable.", 3);
        says("3. The forward odometry wheel does not count. Check its cable.", 4);
        says("Fine: cables (keep their contact).", 6);
    }

    // ---- Before START --------------------------------------------------------------------------------------------------

    /** Somebody sees that before START, and plugs it in. */
    @Test
    public void seesWhatIsUnpluggedBeforeStart() {
        config.batteryVolts = 12;
        hub.loseOdometry(1000);
        List<String> lines = init(new WithCamera());
        assertTrue(lines.toString(), lines.contains("Battery: 12.0 V (not full)"));
        assertTrue(lines.toString(), lines.contains("Odometry: no answer"));
        long about = lines.stream().filter(line -> line.startsWith("The odometry does not answer. Check its cable.")).count();
        assertEquals(lines.toString(), 1, about);
        hub.loseOdometry(0);
        for (int i = 0; i < 100; i++) {
            robot.loopBeforeStart(true);
            hub.advance(LOOP);
            lines = check.before();
        }
        assertTrue(lines.toString(), lines.contains("Odometry: answers"));
        robot.started(false);
        check.run();
        robot.close();
        assertEquals(Collections.emptyList(), check.toFix());
        assertTrue(Arrays.toString(check.result()), Arrays.asList(check.result()).contains("The battery is not full: 12.0 V (not full)."));
    }

    // ---- Hubs ----------------------------------------------------------------------------------------------------------

    /** The wheels of a robot whose hub has no power don't turn, but nobody has to look for four loose cables. */
    @Test
    public void namesTheHubThatFails() {
        hub.expansionHub.plugIn("fl", "fr", "bl", "br");
        init(new Robot());
        robot.started(false);
        hub.expansionHub.losePower(1000);
        check.run();
        robot.close();
        assertEquals(check.toFix().toString(), 1, check.toFix().size());
        assertTrue(check.toFix().toString(), check.toFix().get(0).startsWith("Expansion Hub 2 "));
        assertEquals("Saying it once is enough.", 1,
                screens.stream().filter(each -> each.contains("Expansion Hub 2 ") && each.contains("A: go on")).count());
    }

    /** Nobody can stop a motor on a hub that doesn't hear. But the others have to stand still while the screen says so. */
    @Test
    public void stopsTheWheelsWhenAHubFails() {
        hub.expansionHub.plugIn("launcher", "launcher2");
        when = "Now: back left";
        happens = () -> hub.expansionHub.loseCable(0.3);
        List<String> found = withMechanisms(true, () -> {});
        assertEquals(found.toString(), 1, found.size());
        assertTrue(found.toString(), found.get(0).startsWith("Expansion Hub 2 "));
        assertTrue(screens.toString(), screens.stream().anyMatch(each -> each.startsWith("DRIVE WHEELS\n\nExpansion Hub 2 ")));
    }

    // ---- Cables --------------------------------------------------------------------------------------------------------

    /** A single bad answer comes now and then, and proves nothing. */
    @Test
    public void ignoresASingleBadAnswer() {
        moves = () -> hub.loseOdometry(0.005);
        finds();
        assertEquals(0, buzzes);
    }

    /** With the hub, everything loses its contact that is plugged into it. */
    @Test
    public void namesTheHubAndNotWhatIsPluggedIntoIt() {
        hub.expansionHub.plugIn("pinpoint");
        moves = () -> hub.expansionHub.loseCable(0.3);
        List<String> found = check(new Robot());
        assertEquals(found.toString(), 1, found.size());
        assertTrue(found.toString(), found.get(0).startsWith("Expansion Hub 2 "));
        assertEquals(1, buzzes);
        when = "Turn the FORWARD";
        happens = () -> hub.expansionHub.loseCable(0.3);
        found = check(new Robot());
        assertEquals(found.toString(), 1, found.size());
        assertTrue(found.toString(), found.get(0).startsWith("Expansion Hub 2 "));
    }

    @Test
    public void findsACableThatLosesItsContact() {
        moves = () -> hub.loseOdometry(0.3);
        finds("The odometry lost its contact when somebody moved the cables. Check its cable at both ends, and those of its wheels.");
        assertEquals(1, buzzes);
    }

    /** The FTC SDK asks once more after 0.1 seconds, and gives up after 0.25. */
    private void loses(String plugged) {
        hub.expansionHub.plugIn(plugged);
        for (double seconds : new double[] {0.05, 0.15, 0.3}) {
            buzzes = 0;
            moves = () -> hub.expansionHub.loseCable(seconds);
            List<String> found = withMechanisms(true, () -> {});
            assertEquals(seconds + found.toString(), 1, found.size());
            assertTrue(found.toString(), found.get(0).startsWith("Expansion Hub 2 " + (seconds < 0.25 ? "lost its contact" : "did not answer")));
            assertTrue(found.toString(), found.get(0).contains(". Check the thin cable between it and the Control Hub"));
            assertEquals(1, buzzes);
        }
    }

    @Test
    public void findsAHubThatLosesItsContact() {
        loses("launcher");
    }

    @Test
    public void countsHowOftenAHubLosesItsContact() {
        hub.expansionHub.plugIn("launcher");
        moves = () -> hub.expansionHub.loseCable(0.05);
        when = "Expansion Hub 2: lost its contact";
        happens = () -> hub.expansionHub.loseCable(0.05);
        assertEquals(1, withMechanisms(true, () -> {}).size());
        assertEquals(2, buzzes);
        assertTrue(screens.toString(), screens.stream().anyMatch(each -> each.contains("Expansion Hub 2: lost its contact 2 times")));
    }

    /** They have pulled it off. */
    @Test
    public void findsAHubThatStaysOff() {
        hub.expansionHub.plugIn("launcher");
        moves = () -> hub.expansionHub.loseCable(1000);
        List<String> found = withMechanisms(true, () -> {});
        assertEquals(found.toString(), 1, found.size());
        assertTrue(found.toString(), found.get(0).startsWith("Expansion Hub 2 does not answer. Check the thin cable "));
        assertEquals(1, buzzes);
        assertTrue(screens.toString(), screens.stream().anyMatch(each -> each.contains("Expansion Hub 2: NO CONTACT")));
    }

    /** A servo doesn't answer, so the robot itself rarely asks its hub anything. */
    @Test
    public void findsAHubWithNothingButAServo() {
        loses("claw");
    }

    @Test
    public void findsACameraThatLosesItsContact() {
        moves = () -> hub.cameras().get(0).sends = false;
        assertEquals("[\"Webcam 1\" lost its contact when somebody moved the cables. Check its cable at both ends.]",
                check(new WithCamera()).toString());
        assertEquals(1, buzzes);
    }
}
