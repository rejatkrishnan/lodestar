package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.PodCalibration;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.tuning.AutoTuner;
import io.github.rejatkrishnan.lodestar.tuning.TapeQuestion;
import java.util.Locale;
import java.util.Random;
import org.junit.Test;

/** Robots with a SparkFun OTOS, which looks at the floor instead of having odometry wheels. */
public class OtosTest {
    private static final Pose START = Pose.of(-40, -20, 0);
    private static final Path OUT = Path.from(START).curveTo(0, -20, 0, 0).curveTo(0, 20, 40, 20).turnTo(120).build();
    private static final Path BACK = Path.from(OUT.end()).curveTo(0, 20, 0, 0).curveTo(0, -20, -40, -20).turnTo(0).build();

    private SimHardware hardware;
    private LodestarRobot robot;

    private static double between(Random r, double low, double high) {
        return low + (high - low) * r.nextDouble();
    }

    /** Some robot, with an OTOS that sits anywhere and looks any way. */
    private static SimHardware anyRobot(int i) {
        Random r = new Random(500 + i * 7919L);
        SimConfig c = new SimConfig();
        c.mass = between(r, 7, 17);
        c.halfWheelbase = between(r, 0.14, 0.19);
        c.halfTrack = between(r, 0.14, 0.19);
        c.inertia = c.mass * between(r, 0.023, 0.042);
        c.comForward = between(r, -0.03, 0.03);
        c.twistedFrame = between(r, -0.25, 0.25);
        double rpm = new double[] {223, 312, 435}[i % 3];
        c.freeSpeed = rpm * 2 * Math.PI / 60;
        c.stallTorque = 2.38 * 312 / rpm;
        c.gearFriction = between(r, 0.07, 0.2) * 312 / rpm;
        c.wheelInertia = 0.003 * Math.pow(312 / rpm, 2);
        c.rollerDrag = between(r, 0.02, 0.1);
        c.grip = between(r, 0.7, 1);
        c.batteryVolts = between(r, 12.1, 13.8);
        c.commandDelay = between(r, 0.004, 0.03);
        c.slides = between(r, 0.8, 1);
        for (int k = 0; k < 4; k++) c.motorStrength[k] = between(r, 0.96, 1.04);
        SimHardware h = new SimHardware(c, i);
        h.pods.ticksPerTurn = 537.7 * 312 / rpm;
        for (int k = 0; k < 4; k++) h.motorsBackward[k] = r.nextBoolean();
        h.otos.forward = between(r, -7, 7);
        h.otos.left = between(r, -7, 7);
        h.otos.angle = between(r, -Math.PI, Math.PI);
        h.otos.scaleError = between(r, -0.05, 0.05);
        h.otos.gyroScale = between(r, -0.02, 0.02);
        return h;
    }

    /** What Auto Tune found is right. */
    private static void check(String who, SimHardware h, RobotCalibration found, double inches) {
        PodCalibration at = found.pods;
        assertArrayEquals(who, h.motorsBackward, found.motorReversed);
        assertEquals(who + "angle", 0, Math.toDegrees(Angles.wrap(at.angle - h.otos.angle)), 0.8);
        assertEquals(who + "inches", 1, at.scale * (1 + h.otos.scaleError), 0.009);
        assertEquals(who + "degrees", 1, found.headingScale * (1 + h.otos.gyroScale), 0.0008);
        // The robot turns around a point that is a little off its middle, toward its heavy end.
        assertEquals(who + "in front", h.otos.forward, at.strafeForward, inches);
        assertEquals(who + "left", h.otos.left, at.forwardLeft, inches);
    }

    @Test
    public void tunesManyDifferentRobotsAndDrivesThem() {
        double sum = 0, worst = 0;
        int robots = 24;
        for (int i = 0; i < robots; i++) {
            SimHardware h = anyRobot(i);
            AutoTuner tuner = TestRobot.tune(new TestRobot.WithOtos(), h);
            String who = "robot " + i + ": ";
            assertNull(who + tuner.problem(), tuner.problem());
            check(who, h, tuner.result(), 0.7);
            h.saveCalibration(tuner.result());
            h.place(START);
            LodestarRobot robot = new TestRobot.WithOtos();
            robot.connect(h);
            robot.drive.setPose(START);
            robot.run(robot.drive.follow(OUT));
            for (double t = 0; t < 6; t += 0.010) {
                robot.loop();
                h.advance(0.010);
            }
            double off = h.truePose().distanceTo(OUT.end());
            assertTrue(who + off + " in off", off < 1.6);
            assertEquals(who, 0, h.truePose().headingErrorDegrees(OUT.end()), 0.6);
            double takes = TestRobot.secondsFor(BACK, new TestRobot.WithOtos(), h);
            double like = TestRobot.secondsFor(BACK, new TestRobot.WithOtos(), SimHardware.like(tuner.result(), i));
            assertEquals(who + "one that is made from its tuning", 1, like / takes, 0.08);
            sum += off;
            worst = Math.max(worst, off);
        }
        System.out.printf(Locale.US, "%d robots with an OTOS: %.2f in from the end of a path on average, %.2f in at most%n",
                robots, sum / robots, worst);
        assertTrue(sum / robots < 0.5);
    }

    @Test
    public void somebodyMeasuresOnceAndLinesItUpOnce() {
        SimHardware h = anyRobot(4);
        h.otos.gyroScale = -0.02; // five turns end 36 degrees too early
        Person person = new Person(h, new TestRobot.WithOtos());
        TapeQuestion tape = person.next();
        assertTrue(tape.lines().toString(), tape.lines().toString().contains("exactly along the BACK edge"));
        assertFalse(tape.lines().toString(), tape.lines().toString().contains("B:"));
        person.takesTime(40);
        Pose from = h.truePose();
        person.press(tape, "A");
        TapeQuestion far = person.next();
        person.takesTime(40);
        double inches = h.truePose().relativeTo(from).x;
        assertTrue(inches + " in", inches > 28 && inches < 36);
        person.enter(far, inches);
        person.press(far, "A");
        TapeQuestion line = person.next();
        assertTrue(line.lines().toString(), line.lines().toString().contains("in line with the tape again"));
        assertEquals("it is not at the tape", 0, h.truePose().distanceTo(from), 4);
        int presses = person.lineUp(line, from);
        assertTrue(presses + " presses", presses < 20);
        person.takesTime(20);
        person.press(line, "A");
        assertNull(person.next());
        assertNull(person.tuner.problem());
        assertEquals(3, person.asked);
        check("", h, person.tuner.result(), 0.7);

        // The next time, all of that is known.
        RobotCalibration known = person.tuner.result();
        h.place(Pose.ZERO);
        h.saveCalibration(known);
        person = new Person(h, new TestRobot.WithOtos());
        TapeQuestion again = person.next();
        assertTrue(again.lines().toString(), again.lines().toString().contains("B: keep"));
        person.press(again, "B");
        assertNull(person.next());
        assertNull(person.tuner.problem());
        assertEquals(1, person.asked);
        assertEquals(known.pods.scale, person.tuner.result().pods.scale, 0);
        assertEquals(known.headingScale, person.tuner.result().headingScale, 0);
        check("again ", h, person.tuner.result(), 0.7);
    }

    /** Somebody presses A although the robot is not in line at all. */
    @Test
    public void doesNotBelieveEverything() {
        SimHardware h = new SimHardware(new SimConfig(), 1);
        Person person = new Person(h, new TestRobot.WithOtos());
        person.press(person.next(), "A");
        TapeQuestion far = person.next();
        person.press(far, "B");
        assertNull(person.next());
        assertTrue(person.tuner.problem(), person.tuner.problem().contains("did not drive ahead"));

        h = new SimHardware(new SimConfig(), 1);
        h.otos.gyroScale = 0.12;
        person = new Person(h, new TestRobot.WithOtos());
        TapeQuestion tape = person.next();
        Pose from = h.truePose();
        person.press(tape, "A");
        person.press(person.next(), "A");
        TapeQuestion line = person.next();
        while (Math.abs(h.truePose().headingErrorDegrees(from)) > 1) {
            person.press(line, Math.toDegrees(Angles.wrap(h.truePose().heading - from.heading)) > 0 ? "right" : "left");
            person.wait(0.8);
        }
        person.press(line, "A");
        person.wait(0.1);
        assertNotNull("it believed that", person.tuner.question());
        assertTrue(line.lines().toString(), line.lines().toString().contains("can't be right"));
    }

    @Test
    public void noticesMotorsWithEachOthersNames() {
        for (int one = 0; one < 4; one++) {
            for (int other = 0; other < one; other++) {
                SimHardware h = new SimHardware(new SimConfig(), 1);
                h.motorNames[one] = other;
                h.motorNames[other] = one;
                String problem = TestRobot.tune(new TestRobot.WithOtos(), h).problem();
                assertNotNull(one + " and " + other, problem);
                assertTrue(problem, problem.contains("each other's names"));
            }
        }
        // Front and back have changed places, and so have left and right.
        for (int[] names : new int[][] {{2, 3, 0, 1}, {1, 0, 3, 2}}) {
            SimHardware h = new SimHardware(new SimConfig(), 1);
            h.motorNames = names;
            String problem = TestRobot.tune(new TestRobot.WithOtos(), h).problem();
            assertNotNull(problem);
            assertTrue(problem, problem.contains("did not slide to its left"));
        }
    }

    @Test
    public void doesNotTuneWithoutTheFloor() {
        SimHardware h = new SimHardware(new SimConfig(), 1);
        h.hideFloor(1000);
        String problem = TestRobot.tune(new TestRobot.WithOtos(), h).problem();
        assertTrue(problem, problem.contains("cannot see the floor"));
        h = new SimHardware(new SimConfig(), 1);
        h.loseOdometry(1000);
        problem = TestRobot.tune(new TestRobot.WithOtos(), h).problem();
        assertTrue(problem, problem.contains("does not answer"));
        assertEquals("it moved", 0, h.truePose().distanceTo(Pose.ZERO), 0.1);
    }

    @Test
    public void whatItFoundSurvivesText() {
        RobotCalibration was = TestRobot.tunedWithOtos(), is = RobotCalibration.parse(was.toText());
        assertEquals("OTOS", is.odometry);
        assertEquals(was.pods.angle, is.pods.angle, 1e-6);
        assertEquals(was.pods.scale, is.pods.scale, 1e-6);
        assertEquals(was.pods.forwardLeft, is.pods.forwardLeft, 1e-6);
        assertEquals(was.pods.strafeForward, is.pods.strafeForward, 1e-6);
        assertEquals(was.headingScale, is.headingScale, 1e-6);
        assertEquals(1, RobotCalibration.parse(TestRobot.tunedOnce().toText()).pods.scale, 0);
    }

    /** Auto Tune finds the point that the robot turns around. Robot.java can say where the middle of the robot is. */
    @Test
    public void aRulerSaysWhereTheMiddleIs() {
        SimHardware h = new SimHardware(new SimConfig(), 1);
        h.saveCalibration(TestRobot.tunedWithOtos());
        PodCalibration found = TestRobot.tunedWithOtos().pods;
        for (double wrong : new double[] {0, 8}) {
            LodestarRobot robot = new LodestarRobot() {
                {
                    motors("fl", "fr", "bl", "br");
                    otos("sensor_otos");
                    otosAt(found.strafeForward + 1.5 + wrong, found.forwardLeft - 0.5);
                    hideDashboard();
                }
            };
            robot.connect(TestRobot.notSimulated(h));
            if (wrong == 0) {
                assertTrue(robot.problems().toString(), robot.problems().isEmpty());
                assertTrue(robot.turningPoint(), robot.turningPoint().contains("1.5 in in front of and 0.5 in right of"));
            } else {
                assertTrue(robot.problems().toString(), robot.problems().toString().contains("otosAt(...) in Robot.java is not used"));
            }
        }
    }

    // ---- What can go wrong in a match --------------------------------------------------------------------

    private void begin(int seed, boolean encoders) {
        hardware = new SimHardware(new SimConfig(), seed);
        RobotCalibration tuned = TestRobot.tunedWithOtos();
        assertNotNull(tuned.pods.driveWheels);
        if (!encoders) {
            tuned = tuned.withDrive(tuned.motorReversed, tuned.pods.with(null), tuned.model);
            hardware.encoderCables = new int[] {-1, -1, -1, -1};
        }
        hardware.saveCalibration(tuned);
        hardware.place(START);
        robot = new TestRobot.WithOtos();
        robot.connect(hardware);
        robot.drive.setPose(START);
    }

    private void loops(double seconds) {
        for (double t = 0; t < seconds; t += 0.012) {
            robot.loop();
            hardware.advance(0.012);
        }
    }

    private void run(Command command, double seconds) {
        robot.run(command);
        double limit = hardware.sim.seconds() + seconds;
        while (robot.scheduler().isRunning(command)) {
            loops(0.012);
            assertTrue(command + " took too long", hardware.sim.seconds() < limit);
        }
        assertFalse(command + " was given up", robot.drive.follower().gaveUp());
        loops(0.3);
    }

    /** What happens to the sensor half a second after the robot has set off, and what the drivers have to hear about it. */
    private double match(int seed, boolean encoders, Runnable trouble, String... words) {
        begin(seed, encoders);
        Command out = robot.drive.follow(OUT);
        robot.run(out);
        loops(0.5);
        trouble.run();
        loops(0.7);
        String said = String.valueOf(robot.odometryProblem());
        for (String word : words) assertTrue(said, said.contains(word));
        double limit = hardware.sim.seconds() + 8;
        while (robot.scheduler().isRunning(out)) {
            loops(0.012);
            assertTrue("took too long", hardware.sim.seconds() < limit);
        }
        assertFalse(robot.drive.follower().gaveUp());
        run(robot.drive.follow(BACK), 8);
        assertEquals(0, hardware.truePose().headingErrorDegrees(START), 1.2);
        return hardware.truePose().distanceTo(START);
    }

    /** Its power is gone for this long. After that it knows nothing any more. */
    private void cutPower(double seconds) {
        hardware.loseOdometry(seconds);
        loops(seconds);
        hardware.restartOdometry();
    }

    @Test
    public void theDriveWheelsStandIn() {
        double[] off = new double[3];
        int days = 6;
        for (int day = 0; day < days; day++) {
            off[0] += match(5 + day, true, () -> hardware.loseOdometry(100), "does not answer any more", "drive wheels") / days;
            assertTrue(robot.drive.usesDriveWheels());
            off[1] += match(5 + day, true, () -> cutPower(0.3), "lost its power", "drive wheels") / days;
            assertTrue(robot.drive.usesDriveWheels());
            loops(1);
            assertFalse("the sensor never took over again", robot.drive.usesDriveWheels());
            off[2] += match(5 + day, true, () -> hardware.hideFloor(100), "cannot see the floor", "drive wheels") / days;
        }
        System.out.printf(Locale.US, "An OTOS fails on the way. After two paths the robot is %.2f in off if it does not answer any more, %.2f in"
                + " after a power cut and %.2f in if it no longer sees the floor%n", off[0], off[1], off[2]);
        for (double o : off) assertTrue(o < 1.5);
    }

    /** Without the encoders of the drive motors it has to stop until the sensor works again. */
    @Test
    public void waitsForASensorThatStartsAgain() {
        for (int day = 0; day < 6; day++) {
            double off = match(5 + day, false, () -> cutPower(0.3), "lost its power");
            assertEquals("day " + day, 0, off, 1.8);
            assertEquals(robot.problems().toString(), 2, robot.problems().size()); // it did not answer, and then it had lost its power
            assertNull(robot.odometryProblem());
        }
    }

    @Test
    public void neverRunsAwayWithoutIt() {
        double[] rollsOn = {25, 50, 0.1}; // it goes on for half a second when only the floor is gone
        for (int way = 0; way < 3; way++) {
            begin(5, false);
            if (way == 2) hardware.hideFloor(100);
            loops(1);
            robot.run(robot.drive.follow(OUT));
            if (way < 2) loops(0.5);
            Pose at = hardware.truePose();
            if (way == 0) hardware.loseOdometry(100);
            if (way == 1) hardware.hideFloor(100);
            loops(1.5);
            Pose stands = hardware.truePose();
            loops(3);
            assertEquals("it still moves", 0, hardware.truePose().distanceTo(stands), 0.1);
            assertTrue(robot.drive.isBlind());
            assertEquals("way " + way, 0, stands.distanceTo(at), rollsOn[way]);
        }
    }
}
