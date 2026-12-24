package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.control.DriveModel;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.DriveWheels;
import io.github.rejatkrishnan.lodestar.mechanism.TuningConsole;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.tuning.AutoTuner;
import io.github.rejatkrishnan.lodestar.tuning.TapeQuestion;
import java.lang.reflect.Proxy;
import java.util.Arrays;
import java.util.Locale;
import java.util.Random;
import org.junit.Test;

/** Robots without odometry wheels, which count how far their drive wheels turn. */
public class DriveEncoderTest {
    private static final String[] WHEELS = {"front left", "front right", "back left", "back right"};

    private static RobotCalibration tuned;

    private static class Rookie extends LodestarRobot {
        Rookie(boolean camera) {
            motors("fl", "fr", "bl", "br");
            driveEncoders();
            if (camera) webcam("camera", CameraMount.at(7, 0, 9).pitchUp(35));
            game(new Biobuzz());
            hideDashboard();
        }
    }

    private static synchronized RobotCalibration tunedOnce() {
        if (tuned == null) tuned = TestRobot.tune(new Rookie(false), new SimHardware(new SimConfig(), 1)).result();
        return tuned;
    }

    private static double between(Random r, double low, double high) {
        return low + (high - low) * r.nextDouble();
    }

    /** Some robot, with any motors, wired in any way, whose rollers give way more or less. */
    private static SimHardware anyRobot(int i) {
        Random r = new Random(900 + i * 7919L);
        SimConfig c = new SimConfig();
        c.mass = between(r, 7, 17);
        c.halfWheelbase = between(r, 0.14, 0.19);
        c.halfTrack = between(r, 0.14, 0.19);
        c.inertia = c.mass * between(r, 0.023, 0.042);
        c.comForward = between(r, -0.03, 0.03);
        double rpm = new double[] {223, 312, 435}[i % 3];
        c.freeSpeed = rpm * 2 * Math.PI / 60;
        c.stallTorque = 2.38 * 312 / rpm;
        c.gearFriction = between(r, 0.07, 0.2) * 312 / rpm;
        c.wheelInertia = 0.003 * Math.pow(312 / rpm, 2); // with a higher gear ratio, the inside of the motor turns more often
        c.rollerDrag = between(r, 0.02, 0.1);
        c.grip = between(r, 0.7, 1);
        c.batteryVolts = between(r, 12.1, 13.8);
        c.commandDelay = between(r, 0.004, 0.03);
        c.slides = between(r, 0.8, 1);
        SimHardware h = new SimHardware(c, i);
        h.pods.ticksPerTurn = 537.7 * 312 / rpm;
        for (int k = 0; k < 4; k++) {
            h.motorsBackward[k] = r.nextBoolean();
            h.encodersBackward[k] = r.nextBoolean();
        }
        return h;
    }

    @Test
    public void tunesManyDifferentRobotsAndDrivesThem() {
        Path path = Path.from(-36, -24, 0).lineTo(0, -24).curveTo(24, -24, 24, 0).lineTo(24, 24).turnTo(90).build();
        double sum = 0, worst = 0;
        int robots = 24;
        for (int i = 0; i < robots; i++) {
            SimHardware h = anyRobot(i);
            AutoTuner tuner = TestRobot.tune(new Rookie(false), h);
            String who = "robot " + i + ": ";
            assertNull(who + tuner.problem(), tuner.problem());
            RobotCalibration found = tuner.result();
            assertArrayEquals(who, h.motorsBackward, found.motorReversed);
            DriveWheels wheels = found.pods.driveWheels;
            for (int k = 0; k < 4; k++) {
                assertEquals(who + "encoder " + k, h.motorsBackward[k] != h.encodersBackward[k], wheels.reversed[k]);
            }
            // Wheels that push always slip a little.
            double rolls = 2 * Math.PI * h.sim.config.wheelRadius / 0.0254 / h.pods.ticksPerTurn;
            assertEquals(who, 0.97, wheels.ahead / rolls, 0.05);
            assertEquals(who, 0.97, wheels.sideways / rolls / h.sim.config.slides, 0.05);

            h.saveCalibration(found);
            double off = drive(h, path);
            assertTrue(who + off + " in off", off < 2.5);
            sum += off;
            worst = Math.max(worst, off);
        }
        System.out.printf(Locale.US, "%d robots without odometry wheels: %.2f in from the end of a path on average, %.2f in at most%n",
                robots, sum / robots, worst);
        assertTrue(sum / robots < 0.9);
    }

    /** Fast motors struggle with stiff rollers. With 30% of the power such a robot only creeps to the side, and that says little. */
    @Test
    public void tunesRobotsThatCreepToTheSide() {
        for (int i = 0; i < 12; i++) {
            Random r = new Random(4000 + i * 7919L);
            SimConfig c = new SimConfig();
            double slower = 312.0 / 537;
            c.freeSpeed /= slower;
            c.stallTorque *= slower;
            c.wheelInertia = 0.0005 + 0.0026 * slower * slower;
            c.mass = between(r, 9, 15);
            c.inertia = 0.03 * c.mass;
            c.grip = between(r, 0.65, 0.9);
            c.rollerDrag = between(r, 0.075, 0.1);
            c.gearFriction = between(r, 0.2, 0.25) * slower;
            c.commandDelay = between(r, 0.005, 0.02);
            c.batteryVolts = between(r, 12.1, 13);
            SimHardware h = new SimHardware(c, i);
            LodestarRobot robot = new Rookie(false);
            robot.connect(h);
            AutoTuner tuner = new AutoTuner(robot);
            while (!tuner.step()) h.advance(0.020);
            String who = "robot " + i + ": ";
            assertNull(who + tuner.problem(), tuner.problem());
            DriveModel found = tuner.result().model;
            String all = who + found.kSy + " V and " + found.kVy + " V per in/s to the side, " + found.kVx + " ahead";
            assertTrue(all, found.kSy > 2.5 && Math.abs(found.kVy / found.kVx - 1) < 0.2);
            assertTrue(who + "delay " + found.latency + " instead of " + c.commandDelay, found.latency < c.commandDelay + 0.005);
        }
    }

    /** Drives a path and returns how far the robot is from its end after that. */
    private static double drive(SimHardware h, Path path) {
        h.place(path.start());
        LodestarRobot robot = new Rookie(false);
        robot.connect(h);
        robot.drive.setPose(path.start());
        robot.run(robot.drive.follow(path));
        run(robot, h, 1.2 + path.length() / 25);
        robot.close();
        assertEquals(0, h.truePose().headingErrorDegrees(path.end()), 2.5);
        return h.truePose().distanceTo(path.end());
    }

    private static void run(LodestarRobot robot, SimHardware h, double seconds) {
        for (double end = h.sim.seconds() + seconds; h.sim.seconds() < end; h.advance(0.010)) robot.loop();
    }

    /** The same robot, but nothing knows where it is. Somebody has to measure that. */
    private static RobotHardware real(SimHardware h) {
        return (RobotHardware) Proxy.newProxyInstance(DriveEncoderTest.class.getClassLoader(), new Class<?>[] {RobotHardware.class},
                (proxy, method, args) -> method.getName().equals("isSimulated") ? (Object) false
                        : method.getName().equals("truePose") ? null : method.invoke(h, args));
    }

    /** Somebody with a tape measure and a gamepad. */
    private static final class Person {
        final SimHardware h;
        final AutoTuner tuner;
        int asked;

        Person(SimHardware h) {
            this.h = h;
            LodestarRobot robot = new Rookie(false);
            robot.connect(real(h));
            tuner = new AutoTuner(robot);
        }

        /** Goes on until the next question. */
        TapeQuestion next() {
            while (tuner.question() == null && !tuner.step()) h.advance(0.010);
            if (tuner.question() != null) asked++;
            return tuner.question();
        }

        void press(TapeQuestion question, String button) {
            TuningConsole.Keys keys = new TuningConsole.Keys();
            keys.yes = button.equals("A");
            keys.no = button.equals("B");
            keys.up = button.equals("up");
            keys.down = button.equals("down");
            keys.left = button.equals("left");
            keys.right = button.equals("right");
            question.press(keys);
            tuner.step();
            h.advance(0.010);
        }

        /** The number on the Driver Station. */
        double shown(TapeQuestion question) {
            for (String line : question.lines()) if (line.contains(" cm)")) return Double.parseDouble(line.trim().split(" ")[0]);
            throw new AssertionError("no number in " + question.lines());
        }

        void enter(TapeQuestion question, double inches) {
            while (shown(question) < inches - 0.5) press(question, "right");
            while (shown(question) > inches + 0.5) press(question, "left");
            while (shown(question) < inches - 0.051) press(question, "up");
            while (shown(question) > inches + 0.051) press(question, "down");
        }

        /** Nobody touches a button for a while, and the robot has to stand still. */
        void takesTime(double seconds) {
            Pose stood = h.truePose();
            for (double end = h.sim.seconds() + seconds; h.sim.seconds() < end; h.advance(0.010)) tuner.step();
            assertEquals("it moved while somebody was at it", 0, h.truePose().distanceTo(stood), 0.2);
        }
    }

    @Test
    public void asksHowFarItHasDriven() {
        SimHardware h = anyRobot(4);
        Person person = new Person(h);
        for (int way = 0; way < 2; way++) {
            TapeQuestion tape = person.next();
            assertTrue(tape.lines().toString(), tape.lines().toString().contains(way == 0 ? "BACK edge" : "RIGHT side"));
            person.takesTime(20);
            Pose from = h.truePose();
            person.press(tape, "A");
            TapeQuestion far = person.next();
            person.takesTime(20);
            Pose moved = h.truePose().relativeTo(from);
            double inches = way == 0 ? moved.x : moved.y;
            assertTrue(moved.toString(), inches > 24 && inches < 40);
            person.enter(far, inches);
            person.press(far, "A");
        }
        assertNull(person.next());
        assertNull(person.tuner.problem());
        DriveWheels wheels = person.tuner.result().pods.driveWheels;
        double rolls = 2 * Math.PI * h.sim.config.wheelRadius / 0.0254 / h.pods.ticksPerTurn;
        assertEquals(0.97, wheels.ahead / rolls, 0.05);
        assertEquals(0.97, wheels.sideways / rolls / h.sim.config.slides, 0.05);

        // The next time, all of that is known.
        h.place(Pose.ZERO);
        h.saveCalibration(person.tuner.result());
        person = new Person(h);
        TapeQuestion again = person.next();
        assertTrue(again.lines().toString(), again.lines().toString().contains("B: keep"));
        person.press(again, "B");
        assertNull(person.next());
        assertNotNull(person.tuner.problem(), person.tuner.result());
        assertEquals(wheels.ahead, person.tuner.result().pods.driveWheels.ahead, 0);
        assertEquals(wheels.sideways, person.tuner.result().pods.driveWheels.sideways, 0);
    }

    @Test
    public void believesThePersonThatItWentSomewhereElse() {
        Person person = new Person(new SimHardware(new SimConfig(), 1));
        person.press(person.next(), "A");
        person.press(person.next(), "B");
        assertNull(person.next());
        assertTrue(person.tuner.problem(), person.tuner.problem().contains("did not drive ahead"));
        assertEquals(2, person.asked);
    }

    /** All of its motors have the name of another one, but the person does not notice that it goes the wrong way. */
    @Test
    public void noticesThatItWentSomewhereElse() {
        for (int[] names : new int[][] {{1, 0, 3, 2}, {2, 3, 0, 1}}) {
            SimHardware h = new SimHardware(new SimConfig(), 1);
            h.motorNames = names;
            Person person = new Person(h);
            for (int way = 0; way < 2; way++) {
                TapeQuestion tape = person.next();
                Pose from = h.truePose();
                person.press(tape, "A");
                TapeQuestion far = person.next();
                person.enter(far, h.truePose().distanceTo(from));
                person.press(far, "A");
            }
            assertNull(person.next());
            assertTrue(person.tuner.problem(), person.tuner.problem().contains("wrong order"));
        }
    }

    private static String problem(SimHardware h) {
        String problem = TestRobot.tune(new Rookie(false), h).problem();
        assertNotNull(problem);
        return problem;
    }

    @Test
    public void noticesMotorsWithEachOthersNames() {
        for (int one = 0; one < 4; one++) {
            for (int other = 0; other < one; other++) {
                SimHardware h = new SimHardware(new SimConfig(), 1);
                h.motorNames[one] = other;
                h.motorNames[other] = one;
                String problem = problem(h);
                assertTrue(problem, problem.contains("each other's names"));
            }
        }
    }

    @Test
    public void namesEncodersThatAreNotPluggedInOrSwapped() {
        for (int i = 0; i < 4; i++) {
            SimHardware h = new SimHardware(new SimConfig(), 1);
            h.encoderCables[i] = -1;
            String problem = problem(h);
            assertTrue(problem, problem.startsWith("The encoder of the " + WHEELS[i] + " motor"));

            int other = (i + 1) % 4;
            h = new SimHardware(new SimConfig(), 1);
            h.encoderCables[i] = other;
            h.encoderCables[other] = i;
            problem = problem(h);
            assertTrue(problem, problem.contains("Swap"));
            assertTrue(problem, problem.contains(WHEELS[i] + " ") && problem.contains(WHEELS[other] + " "));
        }
    }

    @Test
    public void whatItFoundSurvivesText() {
        RobotCalibration read = RobotCalibration.parse(tunedOnce().toText());
        DriveWheels was = tunedOnce().pods.driveWheels, is = read.pods.driveWheels;
        assertArrayEquals(was.reversed, is.reversed);
        assertEquals(was.ahead, is.ahead, 1e-6);
        assertEquals(was.sideways, is.sideways, 1e-6);
        assertEquals(was.turning, is.turning, 0.01);
    }

    /** With odometry wheels, Auto Tune finds the same without a tape measure. */
    @Test
    public void odometryWheelsMeasureTheSame() {
        DriveWheels tape = tunedOnce().pods.driveWheels, pods = TestRobot.tunedOnce().pods.driveWheels;
        assertArrayEquals(tape.reversed, pods.reversed);
        assertEquals(1, pods.ahead / tape.ahead, 0.015);
        assertEquals(1, pods.sideways / tape.sideways, 0.015);
        assertEquals(1, pods.turning / tape.turning, 0.015);
    }

    /** A robot that was tuned with odometry wheels does not know how its drive wheels count. */
    @Test
    public void hasToBeTunedLikeThat() {
        SimHardware h = new SimHardware(new SimConfig(), 1);
        LodestarRobot robot = new TestRobot(false, false);
        AutoTuner tuner = TestRobot.tune(robot, h);
        h.saveCalibration(tuner.result());
        robot = new Rookie(false);
        robot.connect(TestRobot.notSimulated(h));
        assertTrue(robot.notReady(), robot.notReady().contains("Auto Tune"));
        h.saveCalibration(tunedOnce());
        robot = new Rookie(false);
        robot.connect(TestRobot.notSimulated(h));
        assertNull(robot.notReady());
    }

    /** In the middle of a match, the cable of one encoder comes off. */
    @Test
    public void goesOnWithThreeEncoders() {
        Path path = Path.from(-48, -24, 0).curveTo(0, -24, 0, 12).lineTo(0, 48).turnTo(120).build();
        double sum = 0;
        for (int i = 0; i < 4; i++) {
            SimHardware h = new SimHardware(new SimConfig(), 10 + i);
            h.saveCalibration(tunedOnce());
            h.place(path.start());
            LodestarRobot robot = new Rookie(false);
            robot.connect(h);
            robot.drive.setPose(path.start());
            robot.run(robot.drive.follow(path));
            run(robot, h, 0.8);
            assertTrue(robot.problems().toString(), robot.problems().isEmpty());
            h.encoderCables[i] = -1;
            run(robot, h, 4);
            String problems = robot.problems().toString();
            assertTrue(problems, problems.contains(WHEELS[i] + " drive motor has stopped counting"));
            double off = h.truePose().distanceTo(path.end());
            assertTrue(WHEELS[i] + ": " + off, off < 3);
            assertEquals(0, h.truePose().headingErrorDegrees(path.end()), 2.5);
            sum += off;
        }
        System.out.printf(Locale.US, "An encoder cable comes off on the way: %.2f in from the end on average%n", sum / 4);
    }

    /** The same cable is still off in the next program. The encoders have been counting since the hub was switched on. */
    @Test
    public void startsWithThreeEncoders() {
        SimHardware h = new SimHardware(new SimConfig(), 10);
        h.saveCalibration(tunedOnce());
        LodestarRobot robot = new Rookie(false);
        robot.connect(h);
        robot.run(robot.drive.goTo(40, 0, 0));
        run(robot, h, 2);
        robot.close();
        for (int i = 0; i < 4; i++) {
            h.encoderCables = new int[] {0, 1, 2, 3};
            h.encoderCables[i] = -1;
            Pose start = Pose.of(-40, 0, 0);
            h.place(start);
            robot = new Rookie(false);
            robot.connect(h);
            robot.drive.setPose(start);
            robot.run(robot.drive.goTo(0, 0, 0));
            run(robot, h, 2);
            assertEquals(WHEELS[i], 0, h.truePose().distanceTo(Pose.of(0, 0, 0)), 2);
            robot.close();
        }
    }

    /** Somebody has plugged the encoder cables into other ports since Auto Tune. A robot that believed them would run away. */
    @Test
    public void stopsWhenItsCablesAreMixedUp() {
        Path path = Path.from(-36, -24, 0).lineTo(-12, -24).curveTo(12, -24, 12, 0).lineTo(12, 36).turnTo(90).build();
        double sum = 0, worst = 0;
        int ways = 0;
        for (int code = 0; code < 256; code++) {
            int[] cables = {code & 3, code >> 2 & 3, code >> 4 & 3, code >> 6};
            if ((1 << cables[0] | 1 << cables[1] | 1 << cables[2] | 1 << cables[3]) != 15) continue; // one is there twice
            SimHardware h = new SimHardware(new SimConfig(), code);
            h.saveCalibration(tunedOnce());
            h.encoderCables = cables;
            h.place(path.start());
            LodestarRobot robot = new Rookie(false);
            robot.connect(h);
            robot.drive.setPose(path.start());
            Command drive = robot.drive.follow(path);
            robot.run(drive);
            run(robot, h, 7);
            assertFalse(robot.scheduler().isRunning(drive));
            Pose is = h.truePose();
            String who = Arrays.toString(cables) + " at " + is + ": ", problem = robot.odometryProblem();
            if (Arrays.equals(cables, new int[] {0, 1, 2, 3})) {
                assertNull(who + problem, problem);
                assertEquals(who, 0, is.distanceTo(path.end()), 3);
                continue;
            }
            assertTrue(who + problem, problem != null && problem.contains("mixed up"));
            assertTrue(who, robot.drive.isBlind() && h.sim.trueVelocity().speed() < 0.1);
            double off = Double.POSITIVE_INFINITY;
            for (int k = 0; k <= 100; k++) off = Math.min(off, path.poseAt(k / 100.0).distanceTo(is));
            sum += off;
            worst = Math.max(worst, off);
            ways++;
        }
        System.out.printf(Locale.US, "Encoder cables are mixed up in %d ways: the robot stops %.1f in from its path on average, %.1f in at"
                + " most%n", ways, sum / ways, worst);
        assertEquals(23, ways);
        assertTrue(worst < 12);
    }

    /** An autonomous is cut off, the robot rolls on, somebody pushes it a little, and then driver control starts. */
    @Test
    public void knowsWhereItIsInTheNextOpMode() {
        SimHardware h = new SimHardware(new SimConfig(), 3);
        h.saveCalibration(tunedOnce());
        Pose start = Pose.of(-40, -30, 90);
        h.place(start);
        LodestarRobot robot = new Rookie(false);
        robot.connect(h);
        robot.drive.setPose(start);
        robot.run(robot.drive.goTo(20, 20, 0));
        run(robot, h, 1);
        Pose cutOff = h.truePose();
        robot.close();
        h.advance(3);
        assertTrue(h.truePose().distanceTo(cutOff) > 4);
        robot = new Rookie(false);
        robot.connect(h);
        robot.drive.resume(180);
        run(robot, h, 0.3);
        assertEquals(0, robot.pose().distanceTo(h.truePose()), 1.2);
        assertEquals(0, robot.pose().headingErrorDegrees(h.truePose()), 1);
    }

    /** Other robots push it to the side, and its drive wheels do not notice. A camera does. */
    @Test
    public void aCameraPutsItBackInItsPlace() {
        double[] off = new double[2];
        for (int camera = 0; camera < 2; camera++) {
            for (int run = 0; run < 3; run++) {
                SimHardware h = new SimHardware(new SimConfig(), 20 + run);
                h.saveCalibration(tunedOnce());
                Pose start = Pose.of(-48, 0, 0);
                h.place(start);
                LodestarRobot robot = new Rookie(camera == 1);
                robot.connect(h);
                robot.drive.setPose(start);
                double[][] stops = {{-48, 40, -40}, {-48, 0, 0}, {-48, -40, 40}}; // at the last one it sees its tags
                for (double[] stop : stops) {
                    robot.run(robot.drive.goTo(stop[0], stop[1], stop[2]));
                    run(robot, h, 1);
                    h.sim.bump(run == 0 ? -60 : 0, run == 0 ? 0 : 80, 1);
                    run(robot, h, 2);
                }
                off[camera] += h.truePose().distanceTo(Pose.of(-48, -40, 40)) / 3;
            }
        }
        System.out.printf(Locale.US, "Three shoves without odometry wheels: %.2f in off, with a camera %.2f in%n", off[0], off[1]);
        assertTrue(off[1] < 2 && off[1] < 0.5 * off[0]);
    }
}
