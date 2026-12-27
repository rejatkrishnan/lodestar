package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.tuning.AutoTuner;
import io.github.rejatkrishnan.lodestar.tuning.Question;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Random;
import org.junit.Test;

/** Robots whose four motor names are in another order in Robot.java than their wheels. */
public class MotorNamesTest {
    private static final List<String> NAMES = Arrays.asList("fl", "fr", "bl", "br"); // as TestRobot says them

    /** All 24 orders. The motor with the first name turns the wheel with the first number, and so on. */
    private static List<int[]> orders() {
        List<int[]> all = new ArrayList<>();
        for (int i = 0; i < 256; i++) {
            int[] order = {i & 3, i >> 2 & 3, i >> 4 & 3, i >> 6};
            if (Arrays.stream(order).distinct().count() == 4) all.add(order);
        }
        return all;
    }

    /** Which wheel each motor turns, for the motors that Lodestar puts at the front left, front right, back left and back right. */
    private static int[] wheels(String[] names, int[] order) {
        int[] its = new int[4];
        for (int i = 0; i < 4; i++) its[i] = order[NAMES.indexOf(names[i])];
        return its;
    }

    private static SimHardware robot(int[] order, int seed) {
        Random random = new Random(seed);
        SimConfig config = new SimConfig();
        config.twistedFrame = 0.2 * (2 * random.nextDouble() - 1);
        config.comForward = 0.03 * (2 * random.nextDouble() - 1);
        SimHardware h = new SimHardware(config, seed);
        h.motorNames = order.clone();
        for (int i = 0; i < 4; i++) h.motorsBackward[i] = random.nextBoolean();
        h.pods.forwardReversed = random.nextBoolean();
        h.pods.strafeReversed = random.nextBoolean();
        h.pods.forwardRightReversed = random.nextBoolean();
        return h;
    }

    /** Whatever the order, it finds out which motor turns which wheel, saves that, and drives its paths. */
    @Test
    public void sortsThemOut() {
        int seed = 0;
        for (int[] order : orders()) {
            boolean threeWheels = seed % 3 == 1;
            SimHardware h = robot(order, seed++);
            String who = Arrays.toString(order) + ": ";
            TestRobot.restartApp();
            AutoTuner tuner = TestRobot.tune(new TestRobot(threeWheels, false), h);
            assertNull(who + tuner.problem(), tuner.problem());
            assertTrue(who + "strayed " + tuner.testPathError(), tuner.testPathError() < 0.3);

            // The file on the robot knows it, too
            RobotCalibration tuned = RobotCalibration.parse(tuner.result().toText());
            String[] names = tuned.motorsOf(NAMES.toArray(new String[0]));
            int[] wheels = wheels(names, order);
            if (Arrays.equals(order, new int[] {3, 2, 1, 0})) {
                // Going by these names, its front is where its back is. That is a matter of taste, and it drives just as well.
                assertArrayEquals(who, order, wheels);
                assertTrue(tuner.summary().toString(), tuner.summary().toString().contains("If you saw its BACK go first"));
                continue;
            }
            assertArrayEquals(who, new int[] {0, 1, 2, 3}, wheels);
            for (int i = 0; i < 4; i++) assertEquals(who + "motor " + i, h.motorsBackward[i], tuned.motorReversed[i]);
            assertEquals(who, h.pods.forwardReversed, tuned.pods.forwardReversed);
            assertEquals(who, h.pods.strafeReversed, tuned.pods.strafeReversed);
            boolean said = tuner.summary().get(0).startsWith("Your motors are not in the order that Robot.java says");
            assertEquals(who, !Arrays.equals(order, new int[] {0, 1, 2, 3}), said);
            if (said) assertTrue(tuner.summary().get(0), tuner.summary().get(0).contains("front left \"" + names[0] + "\", front right \"" + names[1] + "\""));

            h.saveCalibration(tuned);
            TestRobot robot = new TestRobot(threeWheels, false);
            TestRobot.secondsFor(Path.from(0, 0, 0).curveTo(24, 0, 24, 24).turnTo(90).build(), robot, h);
            assertArrayEquals(who, names, robot.motorNames());
        }
    }

    /** Once somebody has corrected the names in the code, what the last Auto Tune found out about the old ones doesn't count any more. */
    @Test
    public void believesTheCodeOnceItHasChanged() {
        String[] before = {"a", "b", "c", "d"}, found = {"b", "a", "c", "d"};
        RobotCalibration tuned = TestRobot.tunedOnce().withMotors(before, found);
        assertArrayEquals(found, tuned.motorsOf(before));
        assertArrayEquals(found, tuned.withHeadingScale(1.001).withOdometry("Pinpoint").motorsOf(before));
        assertArrayEquals(found, RobotCalibration.fromProperties(tuned.toProperties()).motorsOf(before));
        String[] other = {"d", "c", "b", "a"};
        assertArrayEquals(found, tuned.motorsOf(found));
        assertArrayEquals(other, tuned.motorsOf(other));
        assertArrayEquals(before, TestRobot.tunedOnce().withMotors(before, before).motorsOf(before));
        assertTrue(TestRobot.tunedOnce().withMotors(before, before).toText(), !TestRobot.tunedOnce().withMotors(before, before).toText().contains("name"));
    }

    /** On a real robot, somebody has to look which way it goes. Until then it stands still. */
    @Test
    public void asksWhichWayItWent() {
        for (int[] order : new int[][] {{1, 0, 2, 3}, {0, 1, 3, 2}, {2, 1, 3, 0}, {1, 3, 0, 2}}) {
            SimHardware h = robot(order, 5);
            TestRobot robot = new TestRobot(false, false);
            Person person = new Person(h, robot);
            Pose start = h.truePose();
            for (int k = 0; k < 2; k++) {
                Question question = person.next();
                assertNotNull(person.tuner.problem(), question);
                String text = question.lines().toString();
                assertTrue(text, text.contains("WHICH WAY DID IT GO?  " + (k + 1) + " OF 2"));
                assertEquals(text, k == 0, text.contains("D-pad up"));
                person.wait(0.5); // it still rolls a little
                person.takesTime(2);
                Pose moved = h.truePose().relativeTo(start);
                assertEquals(k == 0 ? 0 : 90, Math.toDegrees(Math.atan2(Math.abs(moved.y), Math.abs(moved.x))), 25);
                if (k == 1) person.press(question, "up"); // that isn't one of the answers
                assertNotNull(person.tuner.question());
                person.press(question, k == 0 ? moved.x > 0 ? "up" : "down" : moved.y > 0 ? "left" : "right");
                assertNull(person.tuner.question());
            }
            assertNull(person.next());
            assertNull(person.tuner.problem(), person.tuner.problem());
            assertArrayEquals(new int[] {0, 1, 2, 3}, wheels(person.tuner.result().motorsOf(robot.motorNamesInCode()), order));
        }
    }

    /** A robot with the right names never asks anything. */
    @Test
    public void asksNothingIfTheNamesFit() {
        Person person = new Person(robot(new int[] {0, 1, 2, 3}, 2), new TestRobot(false, false));
        assertNull(person.next());
        assertNull(person.tuner.problem(), person.tuner.problem());
    }

    /** With the plugs of the two odometry wheels swapped, it slides to the side when it means to drive ahead. Somebody has to see that. */
    @Test
    public void saysThatTheOdometryWheelsAreSwapped() {
        SimHardware h = robot(new int[] {0, 1, 2, 3}, 3);
        h.pods.cables[0] = 2;
        h.pods.cables[2] = 0;
        Person person = new Person(h, new TestRobot(false, false));
        Pose start = h.truePose();
        Question question = person.next();
        assertNotNull(person.tuner.problem(), question);
        Pose moved = h.truePose().relativeTo(start);
        assertTrue(moved.toString(), Math.abs(moved.y) > 3 && Math.abs(moved.x) < 2);
        person.press(question, moved.y > 0 ? "left" : "right");
        String said = person.tuner.problem();
        assertTrue(said, said.startsWith("The two kinds of odometry wheels are mixed up.") && said.contains("X port") && said.contains("Swap their plugs"));
        assertNull(person.tuner.result());
    }
}
