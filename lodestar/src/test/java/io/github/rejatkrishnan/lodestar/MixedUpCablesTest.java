package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.PodCalibration;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.sim.SimRobot;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.Random;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** After Auto Tune, somebody has repaired the robot and plugged its cables in another way. */
public class MixedUpCablesTest {
    private static final Pose START = Pose.of(-40, -20, 0);
    private static final Path OUT = Path.from(START).curveTo(0, -20, 0, 0).curveTo(0, 20, 40, 20).turnTo(120).build();
    private static final Path BACK = Path.from(OUT.end()).curveTo(0, 20, 0, 0).curveTo(0, -20, -40, -20).turnTo(0).build();
    private static final String[] NAMES = {"lf", "rf", "lb", "rb"}, WHEELS = {"front left", "front right", "back left", "back right"};
    private static final String NOT_SURE = "The robot does not go where its motors push it. Check the cables of the drive motors and of the"
            + " odometry.", STOPS = " Until that is right, the robot only follows the sticks.";
    private static final String NO_WHEELS = "no odometry wheels", BOTH_CABLES = "Some drive motors seem to have each other's cables";

    private SimHardware hardware;
    private LodestarRobot robot;
    private Random random;

    private static final class Bot extends LodestarRobot {
        Bot(String odometry) {
            motors(NAMES[0], NAMES[1], NAMES[2], NAMES[3]);
            if (odometry.equals("Pinpoint")) pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            else if (odometry.startsWith("two")) twoWheels("forward", "strafe", OdometryPod.GOBILDA_4_BAR);
            else if (odometry.startsWith("three")) threeWheels("left", "right", "strafe", OdometryPod.GOBILDA_4_BAR);
            else if (odometry.equals(NO_WHEELS)) driveEncoders();
            else otos("sensor_otos");
            hideDashboard();
        }
    }

    @Before
    @After
    public void nobodyRemembersAnything() {
        TestRobot.restartApp();
    }

    private void begin(String odometry, RobotCalibration tuned, int day) {
        begin(new SimConfig(), odometry, tuned, day);
    }

    private void begin(SimConfig body, String odometry, RobotCalibration tuned, int day) {
        random = new Random(day);
        hardware = new SimHardware(body, day);
        hardware.saveCalibration(tuned);
        hardware.place(START);
        nextProgram(odometry);
    }

    private void nextProgram(String odometry) {
        nextProgram(new Bot(odometry));
    }

    private void nextProgram(Bot bot) {
        robot = bot;
        robot.connect(hardware);
        while (!robot.loopBeforeStart(true)) hardware.advance(0.010);
        robot.drive.setPose(hardware.truePose());
        robot.started(false);
    }

    private void step() {
        robot.loop();
        hardware.advance(0.007 + 0.008 * random.nextDouble());
    }

    private void drive(double seconds) {
        double until = hardware.sim.seconds() + seconds;
        while (hardware.sim.seconds() < until) step();
    }

    /** Runs a command to its end, and tells how many inches off its path the robot was at most. */
    private double run(String what, Command command, Path path) {
        double limit = hardware.sim.seconds() + 9, farthest = 0;
        robot.run(command);
        while (robot.scheduler().isRunning(command)) {
            step();
            Pose p = hardware.truePose();
            double off = Double.MAX_VALUE;
            for (int i = 0; i <= 100; i++) off = Math.min(off, p.distanceTo(path.poseAt(i / 100.0)));
            farthest = Math.max(farthest, off);
            assertTrue(what + " took too long", hardware.sim.seconds() < limit);
        }
        return farthest;
    }

    private double off(Pose goal) {
        return hardware.truePose().distanceTo(goal);
    }

    private static RobotCalibration tuned(String odometry) {
        if (odometry.equals("Pinpoint")) return TestRobot.tunedOnce();
        return TestRobot.tune(new Bot(odometry), new SimHardware(new SimConfig(), 1)).result();
    }

    /** The other ways to plug in the four motors. For each of them, it says which wheel its motor turns. */
    private static List<int[]> mixUps() {
        List<int[]> all = new ArrayList<>();
        for (int a = 0; a < 4; a++) {
            for (int b = 0; b < 4; b++) {
                for (int c = 0; c < 4; c++) {
                    if (a != b && a != c && b != c && (a != 0 || b != 1 || c != 2)) all.add(new int[] {a, b, c, 6 - a - b - c});
                }
            }
        }
        return all;
    }

    /** The same, but only two of them have changed places. */
    private static List<int[]> exchanges() {
        List<int[]> all = new ArrayList<>();
        for (int[] wheel : mixUps()) {
            int moved = 0;
            for (int i = 0; i < 4; i++) if (wheel[i] != i) moved++;
            if (moved == 2) all.add(wheel);
        }
        return all;
    }

    private static String says(int[] wheel) {
        return "The cables of the drive motors are mixed up: " + list(wheel, "turns")
                + " The robot makes up for that until you put it right.";
    }

    private static String saysOfEncoders(int[] wheel) {
        return "The encoder cables of the drive motors are mixed up: " + list(wheel, "counts")
                + " The robot makes up for that until you put it right.";
    }

    private static String list(int[] wheel, String turns) {
        List<String> parts = new ArrayList<>();
        for (int i = 0; i < 4; i++) {
            if (wheel[i] == i) continue;
            boolean first = parts.isEmpty();
            parts.add("\"" + NAMES[i] + "\" " + (first ? turns + " " : "") + "the " + WHEELS[wheel[i]] + (first ? " wheel" : " one"));
        }
        String last = parts.remove(parts.size() - 1);
        return String.join(", ", parts) + " and " + last + ".";
    }

    @Test
    public void findsTheRightMotors() {
        for (String odometry : new String[] {"Pinpoint", "two wheels", "three wheels", "an OTOS"}) {
            RobotCalibration tuned = tuned(odometry);
            int found = 0, stopped = 0;
            double farthest = 0, out = 0, later = 0;
            for (int[] wheel : mixUps()) {
                String what = odometry + ": " + says(wheel);
                begin(odometry, tuned, 7);
                hardware.motorNames = wheel;
                farthest = Math.max(farthest, run(what, robot.drive.follow(OUT), OUT));
                if (!robot.drive.trusted) {
                    assertEquals(what, Collections.singletonList(NOT_SURE + STOPS), robot.problems());
                    stopped++;
                    continue;
                }
                assertFalse(what + " was given up", robot.drive.follower().gaveUp());
                assertEquals(Collections.singletonList(says(wheel)), robot.problems());
                out = Math.max(out, off(OUT.end()));
                later = Math.max(later, run(what, robot.drive.follow(BACK), BACK));
                assertTrue(what + " ended " + off(START) + " in off", off(START) < 1);
                found++;
            }
            System.out.printf(Locale.US, "Mixed-up drive motors, a robot with %s: %d of 23 found, %d stopped, at most %.1f in off the first"
                    + " path and %.2f in at its end, %.2f in off the second one%n", odometry, found, stopped, farthest, out, later);
            assertTrue(odometry, found >= 20 && farthest < 10 && out < 0.7 && later < 1);
        }
    }

    /** Breaks the odometry in some way. */
    private interface Trouble {
        void with(SimHardware hardware);
    }

    /** The robot can't see where it goes. It has to stop and say why. */
    private void stops(String odometry, String says, Trouble trouble) {
        stops(odometry, tuned(odometry), says, trouble);
    }

    private void stops(String odometry, RobotCalibration tuned, String says, Trouble trouble) {
        double farthest = 0;
        for (int day = 1; day <= 5; day++) {
            String what = odometry + ", day " + day + ": " + says;
            begin(odometry, tuned, day);
            trouble.with(hardware);
            Command command = robot.drive.follow(OUT);
            farthest = Math.max(farthest, run(what, command, OUT));
            assertFalse(what, robot.drive.trusted);
            assertEquals(what, Collections.singletonList(says + STOPS), robot.problems());
            drive(0.5);
            assertEquals(what, 0, hardware.sim.trueVelocity().vx, 0.5);
            // It does nothing that needs the odometry any more, but the driver can still drive.
            run(what, robot.drive.goTo(0, 0, 0), OUT);
            Pose before = hardware.truePose();
            robot.run(robot.drive.sticks(() -> 0.6, () -> 0, () -> 0).robotCentric());
            drive(1);
            Pose moved = hardware.truePose().relativeTo(before);
            assertTrue(what + ": " + moved, moved.x > 5 && Math.abs(moved.y) < 2);
        }
        System.out.printf(Locale.US, "%s: stops at most %.1f in off its path and says: %s%n", odometry, farthest, says);
        assertTrue(says, farthest < 5);
    }

    @Test
    public void stopsWhenTheOdometryIsWrong() {
        String again = " Turn it around, or run \"Lodestar 1: Auto Tune\" again.", exchange = " Exchange them.";
        for (String odometry : new String[] {"Pinpoint", "two wheels"}) {
            stops(odometry, "The two odometry wheels have each other's cables." + exchange, h -> {
                h.pods.cables[0] = 2;
                h.pods.cables[2] = 0;
            });
            stops(odometry, "The forward odometry wheel counts backward." + again, h -> h.pods.forwardReversed ^= true);
            stops(odometry, "The strafe odometry wheel counts backward." + again, h -> h.pods.strafeReversed ^= true);
        }
        stops("three wheels", "The left and the strafe odometry wheel have each other's cables." + exchange, h -> {
            h.pods.cables[0] = 2;
            h.pods.cables[2] = 0;
        });
        stops("three wheels", "The right odometry wheel counts backward." + again, h -> h.pods.forwardRightReversed ^= true);
        stops("an OTOS", "The odometry sensor sits another way round than in the last Auto Tune. Turn it back, or run"
                + " \"Lodestar 1: Auto Tune\" again.", h -> h.otos.angle += Math.PI / 2);
    }

    /** Somebody has forgotten to plug in the odometry wheels. Drive wheels with encoders take their place. */
    @Test
    public void goesOnWithoutAnyOdometryWheelIfItCan() {
        String check = " Check that nothing blocks them, that they touch the floor, and their cables.";
        Trouble unplugged = h -> {
            h.pods.forwardRolls = h.pods.strafeRolls = 0;
            h.pods.cables[1] = 0; // the right one reads the left one, which stands
        };
        for (String odometry : new String[] {"Pinpoint", "two wheels", "three wheels"}) {
            RobotCalibration tuned = tuned(odometry);
            double farthest = 0, end = 0;
            for (int day = 1; day <= 5; day++) {
                begin(odometry, tuned, day);
                unplugged.with(hardware);
                farthest = Math.max(farthest, run(odometry + ", day " + day, robot.drive.follow(OUT), OUT));
                end = Math.max(end, off(OUT.end()));
                assertFalse(robot.drive.follower().gaveUp());
                List<String> said = robot.problems();
                String last = said.isEmpty() ? "" : said.get(said.size() - 1);
                assertTrue(said.toString(), last.startsWith("All odometry wheels have stopped rolling along with the robot." + check));
            }
            System.out.printf(Locale.US, "%s, not plugged in: goes on by its drive wheels, at most %.1f in off its path and %.1f in at its"
                    + " end%n", odometry, farthest, end);
            assertTrue(farthest < 6 && end < 5);
            stops(odometry, tuned.withDrive(tuned.motorReversed, tuned.pods.with(null), tuned.model),
                    "The odometry wheels do not count how the robot drives." + check, unplugged);
        }
    }

    /** Two motors have each other's encoder cables, or each other's power cables. */
    @Test
    public void sortsOutOneExchangeWithoutOdometryWheels() {
        RobotCalibration tuned = tuned(NO_WHEELS);
        for (boolean power : new boolean[] {false, true}) {
            int found = 0, stopped = 0;
            double farthest = 0, out = 0, later = 0;
            for (int[] wheel : exchanges()) {
                for (int day = 1; day <= 4; day++) {
                    String said = power ? says(wheel) : saysOfEncoders(wheel), what = "day " + day + ": " + said;
                    TestRobot.restartApp();
                    begin(NO_WHEELS, tuned, day);
                    hardware.encoderCables = wheel;
                    if (power) hardware.motorNames = wheel; // and their encoders stay where they were
                    farthest = Math.max(farthest, run(what, robot.drive.follow(OUT), OUT));
                    assertEquals(what, 1, robot.problems().size());
                    if (!robot.drive.trusted) {
                        assertTrue(robot.problems().toString(), robot.problems().get(0).endsWith(STOPS));
                        stopped++;
                        continue;
                    }
                    assertEquals(Collections.singletonList(said), robot.problems());
                    assertFalse(what + " was given up", robot.drive.follower().gaveUp());
                    out = Math.max(out, off(OUT.end()));
                    later = Math.max(later, run(what, robot.drive.follow(BACK), BACK));
                    assertTrue(what + " ended " + off(START) + " in off", off(START) < 3);
                    found++;
                }
            }
            System.out.printf(Locale.US, "Two drive motors have each other's %s cables, a robot without odometry wheels: %d of 24 found, %d"
                    + " stopped, at most %.1f in off the first path and %.2f in at its end, %.2f in off the second one%n",
                    power ? "power" : "encoder", found, stopped, farthest, out, later);
            assertTrue(found >= 22 && farthest < 12 && out < 2 && later < 3);
        }
    }

    /** Such a robot can't see which side is its front. So it only knows that something is wrong with its cables, and must not guess. */
    @Test
    public void doesNotGuessWithoutOdometryWheels() {
        RobotCalibration tuned = tuned(NO_WHEELS);
        int stopped = 0;
        for (int[] wheel : exchanges()) {
            for (int day = 1; day <= 4; day++) {
                TestRobot.restartApp();
                begin(NO_WHEELS, tuned, day);
                hardware.motorNames = wheel; // with their encoders
                run("both cables", robot.drive.follow(OUT), OUT);
                assertFalse(robot.drive.cables.hasOtherCables());
                if (robot.drive.trusted) continue;
                stopped++;
                assertEquals(1, robot.problems().size());
                String said = robot.problems().get(0), one = pair(wheel, true), other = pair(wheel, false);
                String check = " Check that both cables of each drive motor are where they were in the last Auto Tune." + STOPS;
                assertTrue(said, said.endsWith(check));
                if (!said.startsWith(BOTH_CABLES)) continue;
                assertTrue(said + " It was " + one, said.contains("most likely " + one + ", or " + other)
                        || said.contains("most likely " + other + ", or " + one));
            }
        }
        System.out.printf(Locale.US, "Two drive motors have changed places with both cables, a robot without odometry wheels: it stops in"
                + " %d of 24 drives%n", stopped);
        assertTrue(stopped >= 12);

        double farthest = 0;
        int ways = 0;
        List<int[]> exchanges = exchanges();
        for (int[] wheel : mixUps()) {
            if (exchanges.stream().anyMatch(one -> Arrays.equals(one, wheel))) continue;
            TestRobot.restartApp();
            begin(NO_WHEELS, tuned, 5);
            hardware.encoderCables = wheel;
            farthest = Math.max(farthest, run(Arrays.toString(wheel), robot.drive.follow(OUT), OUT));
            assertFalse(Arrays.toString(wheel), robot.drive.trusted);
            assertTrue(robot.problems().toString(), robot.problems().get(0).endsWith(STOPS));
            ways++;
        }
        System.out.printf(Locale.US, "More encoder cables mixed up, in %d ways: stops at most %.1f in off its path%n", ways, farthest);
        assertEquals(17, ways);
        assertTrue(farthest < 8);
    }

    /** The names of the two motors that have changed places, or of the other two. */
    private static String pair(int[] wheel, boolean moved) {
        List<String> names = new ArrayList<>();
        for (int i = 0; i < 4; i++) if (wheel[i] != i == moved) names.add("\"" + NAMES[i] + "\"");
        return names.get(0) + " and " + names.get(1);
    }

    /** Drive wheels slip when something hits the robot or holds it. That must not look like mixed-up cables. */
    @Test
    public void suspectsNoHealthyRobotWithoutOdometryWheels() {
        RobotCalibration tuned = tuned(NO_WHEELS);
        int tests = 0;
        for (int day = 1; day <= 20; day++) {
            TestRobot.restartApp();
            begin(NO_WHEELS, tuned, day);
            robot.run(robot.drive.follow(OUT));
            drive(0.3 + random.nextDouble());
            hardware.sim.bump(40 * random.nextDouble() - 20, 40 * random.nextDouble() - 20, 2 * random.nextGaussian());
            drive(2.5);
            hardware.sim.walls(Math.max(Math.abs(hardware.truePose().x), Math.abs(hardware.truePose().y)) + 12, 18, 18);
            robot.run(robot.drive.follow(BACK));
            drive(4);
            assertEquals(Collections.emptyList(), robot.problems());
            assertTrue(robot.drive.trusted);
            assertFalse(robot.drive.cables.hasOtherCables());
            tests += robot.drive.cables.tests();
        }
        System.out.println("20 healthy robots without odometry wheels try their wheels " + tests + " times");
        assertTrue(tests <= 5);
    }

    private static final int[] FRONT_AND_BACK = {2, 1, 0, 3}, LEFT_AND_RIGHT = {1, 0, 2, 3};

    /** People still carry the robot around then, or look at its wheels. */
    @Test
    public void nothingMovesBetweenInitAndStart() {
        begin("Pinpoint", TestRobot.tunedOnce(), 3);
        robot = new Bot("Pinpoint");
        robot.connect(hardware);
        hardware.motorNames = LEFT_AND_RIGHT;
        for (int i = 0; i < 1000; i++) {
            if (i % 100 < 30) hardware.sim.bump(3 * random.nextGaussian(), 3 * random.nextGaussian(), random.nextGaussian());
            robot.loopBeforeStart(true);
            for (double power : robot.drive.lastPowers()) assertEquals(0, power, 0);
            hardware.advance(0.010);
        }
        assertEquals(0, robot.drive.cables.tests());
    }

    /** Drives until the robot tries its wheels. */
    private void driveUntilItTries() {
        double limit = hardware.sim.seconds() + 5;
        while (!robot.drive.cables.isTesting()) {
            step();
            assertTrue("it never tries its wheels", hardware.sim.seconds() < limit);
        }
    }

    /** Nothing may move any more when the driver lets go of the sticks. The robot goes on with its test when it moves anyway. */
    @Test
    public void waitsWhileNobodyDrives() {
        begin("Pinpoint", TestRobot.tunedOnce(), 3);
        hardware.motorNames = LEFT_AND_RIGHT;
        double[] stick = {1};
        robot.run(robot.drive.sticks(() -> stick[0], () -> 0, () -> 0).robotCentric());
        for (int i = 0; i < 3; i++) {
            driveUntilItTries();
            drive(0.02 * i);
            stick[0] = 0;
            drive(0.31);
            for (int k = 0; k < 100; k++) {
                step();
                for (double power : robot.drive.lastPowers()) assertEquals(0, power, 0);
            }
            assertTrue(robot.problems().isEmpty());
            stick[0] = 1;
        }
        drive(1.5);
        assertEquals(1, robot.drive.cables.tests());
        assertEquals(Collections.singletonList(says(LEFT_AND_RIGHT)), robot.problems());
        Pose before = hardware.truePose();
        drive(0.5);
        Pose moved = hardware.truePose().relativeTo(before);
        assertTrue(moved.toString(), moved.x > 15 && Math.abs(moved.y) < 1);
    }

    /** Without that, driver control would begin with the wrong cables after each autonomous. */
    @Test
    public void remembersTheCablesUntilTheyArePutBack() {
        SimConfig body = new SimConfig();
        body.mass = 11.2;
        body.inertia = 0.24;
        body.comHeight = 0.24;
        body.rockShare = 0.5;
        body.twistedFrame = 0.25;
        body.grip = 0.65;
        RobotCalibration tuned = TestRobot.tune(new Bot("Pinpoint"), new SimHardware(body, 1)).result();
        int found = 0;
        double farthest = 0;
        for (int[] wheel : mixUps()) {
            String what = says(wheel);
            TestRobot.restartApp();
            begin(body, "Pinpoint", tuned, 11);
            hardware.motorNames = wheel;
            run(what, robot.drive.follow(OUT), OUT);
            assertEquals(what, 1, robot.drive.cables.tests());
            robot.close();
            if (!robot.drive.trusted) continue;
            found++;

            nextProgram("Pinpoint");
            String then = "The cables of the drive motors were mixed up: " + list(wheel, "turned") + " That was in the last program."
                    + " The robot still goes by it, but if you have put it right, it will notice.";
            assertEquals("already between INIT and START", Collections.singletonList(then), robot.problems());
            assertEquals(what, 0, run(what, robot.drive.follow(BACK), BACK), 0.8);
            assertEquals(what, 0, robot.drive.cables.tests());
            robot.close();

            hardware.motorNames = new int[] {0, 1, 2, 3};
            nextProgram("Pinpoint");
            farthest = Math.max(farthest, run("Put back. " + what, robot.drive.follow(OUT), OUT));
            assertEquals(what, 1, robot.drive.cables.tests());
            assertEquals(what, Collections.emptyList(), robot.problems());
            assertEquals(what, 0, off(OUT.end()), 0.5);
            robot.close();

            nextProgram("Pinpoint");
            assertEquals(Collections.emptyList(), robot.problems());
            assertEquals(what, 0, run(what, robot.drive.follow(BACK), BACK), 0.8);
            assertEquals(what, 0, robot.drive.cables.tests());
        }
        System.out.printf(Locale.US, "Drive motors with their own cables again: %d of %d robots notice it, at most %.1f in off the path%n",
                found, found, farthest);
        assertTrue(found + " found, at most " + farthest + " in off", found >= 20 && farthest < 6);
    }

    @Test
    public void remembersThemWithoutOdometryWheels() {
        RobotCalibration tuned = tuned(NO_WHEELS);
        for (boolean power : new boolean[] {false, true}) {
            int found = 0, later = 0;
            for (int[] wheel : exchanges()) {
                TestRobot.restartApp();
                begin(NO_WHEELS, tuned, 1);
                hardware.encoderCables = wheel;
                if (power) hardware.motorNames = wheel;
                run("first program", robot.drive.follow(OUT), OUT);
                robot.close();
                if (!robot.drive.trusted) continue;
                found++;

                nextProgram(NO_WHEELS);
                String said = robot.problems().toString();
                assertTrue(said, said.contains(" were mixed up: " + list(wheel, power ? "turned" : "counted") + " That was in the last"));
                String what = said + (power ? " (power)" : " (encoders)");
                assertEquals(what, 0, run(what, robot.drive.follow(BACK), BACK), 2.5);
                assertEquals(what, 0, robot.drive.cables.tests());
                robot.close();

                hardware.encoderCables = new int[] {0, 1, 2, 3};
                hardware.motorNames = new int[] {0, 1, 2, 3};
                nextProgram(NO_WHEELS);
                run("Put back. " + what, robot.drive.follow(OUT), OUT);
                robot.close();
                if (robot.drive.trusted) {
                    later++;
                    assertEquals(Collections.emptyList(), robot.problems());
                }

                nextProgram(NO_WHEELS);
                assertEquals("it begins anew", Collections.emptyList(), robot.problems());
                assertEquals(what, 0, run(what, robot.drive.follow(BACK), BACK), 2.5);
                assertEquals(what, 0, robot.drive.cables.tests());
            }
            System.out.printf("Without odometry wheels, %d robots remember their %s cables, and %d notice that they were put back%n", found,
                    power ? "power" : "encoder", later);
            assertTrue(found >= 5 && later >= found - 1);
        }
    }

    /** Now the drive motors have their own cables again, but somebody has made another mistake. The robot has to notice both. */
    @Test
    public void noticesWhatARepairHasBroken() {
        RobotCalibration tuned = TestRobot.tunedOnce();
        for (boolean forgotten : new boolean[] {true, false}) {
            TestRobot.restartApp();
            begin("Pinpoint", tuned, 4);
            hardware.motorNames = LEFT_AND_RIGHT;
            run("mixed up", robot.drive.follow(OUT), OUT);
            assertEquals(Collections.singletonList(says(LEFT_AND_RIGHT)), robot.problems());
            robot.close();

            hardware.motorNames = new int[] {0, 1, 2, 3};
            if (forgotten) {
                hardware.pods.forwardRolls = hardware.pods.strafeRolls = 0;
            } else {
                hardware.pods.cables[0] = 2;
                hardware.pods.cables[2] = 0;
            }
            nextProgram("Pinpoint");
            double farthest = run("after the repair", robot.drive.follow(BACK), BACK);
            String said = robot.problems().toString();
            assertEquals(said, 1, robot.problems().size());
            assertFalse(said, robot.drive.cables.hasOtherCables());
            assertTrue("went " + farthest + " in off", farthest < 6);
            if (forgotten) {
                assertTrue(said, said.contains("All odometry wheels have stopped rolling along with the robot."));
                assertEquals(0, off(BACK.end()), 5);
                continue;
            }
            assertTrue(said, said.contains("The two odometry wheels have each other's cables. Exchange them." + STOPS));
            Pose before = hardware.truePose();
            robot.run(robot.drive.sticks(() -> 0.6, () -> 0, () -> 0).robotCentric());
            drive(1);
            Pose moved = hardware.truePose().relativeTo(before);
            assertTrue("the sticks: " + moved, moved.x > 5 && Math.abs(moved.y) < 2);
        }
    }

    /** Whatever Auto Tune finds is right, so nobody goes by what was wrong before it. */
    @Test
    public void aNewAutoTuneForgetsWhatWasWrong() {
        begin("Pinpoint", TestRobot.tunedOnce(), 5);
        hardware.motorNames = FRONT_AND_BACK;
        run("first program", robot.drive.follow(OUT), OUT);
        assertEquals(Collections.singletonList(says(FRONT_AND_BACK)), robot.problems());
        robot.close();
        hardware.motorNames = new int[] {0, 1, 2, 3};
        hardware.place(START);
        hardware.saveCalibration(TestRobot.tune(new Bot("Pinpoint"), hardware).result());
        hardware.place(START);
        nextProgram("Pinpoint");
        assertEquals(Collections.emptyList(), robot.problems());
        assertEquals(0, run("after Auto Tune", robot.drive.follow(OUT), OUT), 0.7);
        assertEquals(0, robot.drive.cables.tests());
        assertEquals(Collections.emptyList(), robot.problems());
    }

    /** As long as nothing seems wrong, looking must not change what the robot does. */
    @Test
    public void theRightCablesChangeNothing() {
        List<Pose> places = new ArrayList<>();
        for (boolean looks : new boolean[] {true, false}) {
            begin("Pinpoint", TestRobot.tunedOnce(), 6);
            if (!looks) robot.drive.cables.switchOff();
            robot.run(robot.drive.follow(OUT));
            for (int i = 0; i < 300; i++) {
                step();
                if (looks) places.add(hardware.truePose());
                else assertEquals("loop " + i, places.get(i).toString(), hardware.truePose().toString());
                if (!looks) assertEquals("loop " + i, 0, places.get(i).distanceTo(hardware.truePose()), 0);
            }
            assertEquals(0, robot.drive.cables.tests());
            TestRobot.restartApp();
        }
    }

    /** On a stand, the odometry wheels stay where they are. That is no reason to say anything, and trying once is enough. */
    @Test
    public void triesItsWheelsOnceOnAStandUnlessItMustNot() {
        SimConfig stand = new SimConfig();
        stand.onWheels = 0;
        for (boolean may : new boolean[] {true, false}) {
            TestRobot.restartApp();
            begin(stand, "Pinpoint", TestRobot.tunedOnce(), 8);
            robot.close();
            Bot bot = new Bot("Pinpoint");
            if (!may) bot.noCableCheck();
            nextProgram(bot);
            Command command = robot.drive.follow(OUT);
            robot.run(command);
            drive(6);
            assertFalse(robot.scheduler().isRunning(command));
            assertEquals(may ? 1 : 0, robot.drive.cables.tests());
            assertEquals(Collections.emptyList(), robot.problems());
        }
    }

    /** In a match, other robots push this one all the time. It must not take itself out of the match again and again to try its wheels. */
    @Test
    public void inAMatchItTriesItsWheelsOnceAtMost() {
        for (int day = 1; day <= 12; day++) {
            TestRobot.restartApp();
            begin("Pinpoint", TestRobot.tunedOnce(), day);
            robot.run(robot.drive.sticks(() -> 0, () -> 0, () -> 0));
            drive(0.2);
            robot.run(robot.drive.holdPosition());
            SimRobot other = new SimRobot(new Vec2[] {new Vec2(START.x, START.y + 30), new Vec2(START.x + 2, START.y)}, new double[] {0, 0.5});
            hardware.others.add(other);
            drive(3);
            assertTrue("day " + day + ": it was pushed", other.hits > 0);
            assertEquals("day " + day + ": tests while it holds its place", 0, robot.drive.cables.tests());

            // Now it wants to go somewhere, and three of them drive around where it has to go through.
            for (int i = 0; i < 3; i++) {
                Vec2[] route = new Vec2[12];
                for (int k = 0; k < route.length; k++) {
                    Pose p = OUT.poseAt(random.nextDouble());
                    route[k] = new Vec2(p.x + 40 * random.nextDouble() - 20, p.y + 40 * random.nextDouble() - 20);
                }
                hardware.others.add(new SimRobot(route, new double[route.length]));
            }
            for (int i = 0; i < 4; i++) {
                robot.run(robot.drive.follow(OUT));
                drive(1.5);
                robot.run(robot.drive.follow(BACK));
                drive(1.5);
            }
            assertTrue("day " + day + ": " + robot.problems(), robot.problems().isEmpty() && robot.drive.trusted);
            assertTrue("day " + day + ": " + robot.drive.cables.tests() + " tests", robot.drive.cables.tests() <= 1);
        }
    }

    /** The odometry fails just when the robot tries its wheels. Nobody sees what they do then, but the driver still wants to drive. */
    @Test
    public void givesTheWheelsBackWhenTheOdometryFails() {
        RobotCalibration tuned = TestRobot.tunedOnce();
        for (PodCalibration pods : new PodCalibration[] {tuned.pods, tuned.pods.with(null)}) {
            begin("Pinpoint", tuned.withDrive(tuned.motorReversed, pods, tuned.model), 7);
            hardware.motorNames = LEFT_AND_RIGHT;
            robot.run(robot.drive.sticks(() -> 1, () -> 0, () -> 0).robotCentric());
            driveUntilItTries();
            drive(0.1);
            hardware.loseOdometry(2);
            drive(1);
            double most = 0;
            for (double power : robot.drive.lastPowers()) most = Math.max(most, power);
            assertTrue("the sticks do nothing", most > 0.5);
            drive(3);
            assertTrue(robot.problems().toString(), robot.problems().contains(says(LEFT_AND_RIGHT)));
        }
    }
}
