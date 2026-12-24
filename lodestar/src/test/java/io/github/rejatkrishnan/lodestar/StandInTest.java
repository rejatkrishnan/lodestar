package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.control.Tuning;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.DriveWheels;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.Locale;
import org.junit.Test;

/** The odometry fails in the middle of a match, and the drive wheels stand in for it. */
public class StandInTest {
    private static final Pose START = Pose.of(-40, -20, 0);
    private static final Path OUT = Path.from(START).curveTo(0, -20, 0, 0).curveTo(0, 20, 40, 20).turnTo(120).build();
    private static final Path BACK = Path.from(OUT.end()).curveTo(0, 20, 0, 0).curveTo(0, -20, -40, -20).turnTo(0).build();

    private SimHardware hardware;
    private LodestarRobot robot;

    private void begin(int seed) {
        hardware = new SimHardware(new SimConfig(), seed);
        hardware.saveCalibration(TestRobot.tunedOnce());
        hardware.place(START);
        robot = new LodestarRobot() {
            {
                motors("fl", "fr", "bl", "br");
                pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
                hideDashboard();
            }
        };
        robot.connect(hardware);
        robot.drive.setPose(START);
    }

    private void loops(double seconds) {
        for (double t = 0; t < seconds; t += 0.012) {
            robot.loop();
            hardware.advance(0.012);
        }
    }

    private void run(Command command) {
        robot.run(command);
        double limit = hardware.sim.seconds() + 6;
        while (robot.scheduler().isRunning(command)) {
            loops(0.012);
            assertTrue(command + " took too long", hardware.sim.seconds() < limit);
        }
        assertFalse(command + " was given up", robot.drive.follower().gaveUp());
    }

    /** How far the robot is from where it should be, in inches. */
    private double off(Pose goal) {
        return hardware.truePose().distanceTo(goal);
    }

    @Test
    public void finishesTheAutonomous() {
        double out = 0, back = 0, turned = 0;
        for (int day = 0; day < 8; day++) {
            begin(5 + day);
            robot.run(robot.drive.follow(OUT));
            loops(0.5);
            hardware.loseOdometry(100);
            loops(3);
            assertTrue(robot.drive.usesDriveWheels());
            assertFalse(robot.drive.isBlind() || robot.drive.follower().gaveUp());
            out += off(OUT.end()) / 8;
            run(robot.drive.follow(BACK));
            back += off(START) / 8;
            turned += Math.abs(hardware.truePose().headingErrorDegrees(START)) / 8;
            assertEquals("day " + day, 0, off(START), 3);
            assertEquals(robot.problems().toString(), 1, robot.problems().size());
            assertTrue(robot.problems().get(0), robot.problems().get(0).contains("goes by its drive wheels"));
        }
        System.out.printf(Locale.US, "The Pinpoint fails on the way: %.2f in off after the first path, %.2f in and %.2f degrees after the"
                + " way back%n", out, back, turned);
        assertTrue(out < 1.2 && back < 1.8 && turned < 1);
    }

    /** The Pinpoint has gone on counting, so it knows better where the robot is. */
    @Test
    public void believesTheOdometryAgainOnceItIsBack() {
        begin(5);
        robot.run(robot.drive.follow(OUT));
        loops(0.5);
        hardware.loseOdometry(1);
        loops(3);
        assertFalse(robot.drive.usesDriveWheels());
        assertNull(robot.odometryProblem());
        assertEquals(0, off(OUT.end()), 0.6);
        assertEquals(0, robot.pose().distanceTo(hardware.truePose()), 0.4);
    }

    /** If it begins from zero, the drive wheels say how far the robot went meanwhile. */
    @Test
    public void goesOnFromThereWhenTheOdometryStartsAgain() {
        begin(5);
        robot.run(robot.drive.follow(OUT));
        loops(0.5);
        hardware.loseOdometry(0.6);
        loops(0.6);
        hardware.restartOdometry();
        loops(3);
        assertFalse(robot.drive.usesDriveWheels());
        assertEquals(0, off(OUT.end()), 1.5);
        assertEquals(0, robot.pose().distanceTo(hardware.truePose()), 1.5);
        assertEquals(0, robot.pose().headingErrorDegrees(hardware.truePose()), 1.5);
    }

    /** What somebody says about the robot's place while its odometry is silent still counts afterward. */
    @Test
    public void remembersWhereSomebodyHasPutIt() {
        begin(5);
        hardware.loseOdometry(1);
        loops(0.5);
        Pose other = Pose.of(30, 10, 90);
        hardware.place(other);
        robot.drive.setPose(other);
        loops(1);
        assertFalse(robot.drive.usesDriveWheels());
        assertEquals(0, robot.pose().distanceTo(other), 0.2);
        assertEquals(0, robot.pose().headingErrorDegrees(other), 0.5);
    }

    /** Wheels that push hard slip, and then they no longer say how far the robot went. */
    @Test
    public void sparesItsWheelsMeanwhile() {
        begin(5);
        Tuning tuning = robot.tuning();
        double usual = tuning.hardestPush();
        loops(0.3);
        assertEquals(usual, tuning.hardestPush(), 0);
        hardware.loseOdometry(0.5);
        loops(0.3);
        assertTrue(tuning.hardestPush() < 0.5 * usual);
        loops(1);
        assertTrue(tuning.hardestPush() < 0.5 * usual); // it could fail again at any moment
        loops(1);
        assertEquals(usual, tuning.hardestPush(), 0);
    }

    /** Somebody has mixed up the cables since Auto Tune. A robot that believed these encoders would run away. */
    @Test
    public void doesNotBelieveEncodersThatAreMixedUp() {
        int[][] mixedUp = {{1, 0, 2, 3}, {2, 1, 0, 3}, {3, 2, 0, 1}, {-1, 1, 2, -1}};
        for (int[] cables : mixedUp) {
            begin(5);
            hardware.encoderCables = cables;
            run(robot.drive.follow(OUT));
            hardware.loseOdometry(100);
            loops(0.3);
            Command back = robot.drive.follow(BACK);
            robot.run(back);
            loops(2.5);
            assertTrue(robot.drive.isBlind());
            assertFalse(robot.drive.usesDriveWheels() || robot.scheduler().isRunning(back));
            assertEquals("it drove", 0, off(OUT.end()), 0.5);
            assertEquals(robot.problems().toString(), 1, robot.problems().size());
        }
    }

    /** As long as the robot only drives ahead, the cables on one side can be mixed up and all seems to be well. */
    @Test
    public void noticesMixedUpCablesWhileTheyStandIn() {
        begin(5);
        hardware.encoderCables = new int[] {2, 1, 0, 3};
        run(robot.drive.goTo(-10, -20, 0));
        hardware.loseOdometry(4);
        loops(0.5);
        assertTrue(robot.drive.usesDriveWheels());
        assertFalse(robot.odometryProblem(), robot.odometryProblem().contains("encoders"));
        Command aside = robot.drive.goTo(-10, 30, 0);
        robot.run(aside);
        loops(3);
        assertTrue(robot.odometryProblem(), robot.odometryProblem().contains("encoders of the drive motors do not count"));
        assertTrue(robot.drive.isBlind());
        assertFalse(robot.drive.usesDriveWheels() || robot.scheduler().isRunning(aside));
        assertEquals("it ran away", 0, off(Pose.of(-10, -20, 0)), 25);
        // The Pinpoint has gone on counting all the time.
        loops(1);
        assertNull(robot.odometryProblem());
        assertEquals(0, robot.pose().distanceTo(hardware.truePose()), 0.6);
        // It does not believe them again.
        hardware.loseOdometry(1);
        loops(0.5);
        assertTrue(robot.drive.isBlind());
    }

    /** One of the four may be missing. */
    @Test
    public void threeEncodersAreEnough() {
        for (int missing = 0; missing < 4; missing++) {
            begin(5);
            hardware.encoderCables[missing] = -1;
            run(robot.drive.follow(OUT));
            hardware.loseOdometry(100);
            run(robot.drive.follow(BACK));
            assertEquals(0, off(START), 3);
            assertTrue(robot.problems().toString(), robot.odometryProblem().contains("drive motor has stopped counting"));
        }
    }

    /** Auto Tune learns to read the encoders on the way, and what it found is saved. */
    @Test
    public void autoTuneLearnsToReadTheEncoders() {
        DriveWheels found = RobotCalibration.parse(TestRobot.tunedOnce().toText()).pods.driveWheels;
        assertNotNull(found);
        // One wheel turns by so much for each inch ahead. The rollers let it slide a little further to the side than it rolls.
        double ticksPerInch = 537.7 / (Math.PI * 4.094);
        assertEquals(1, found.ahead * ticksPerInch, 0.02);
        assertEquals(1, found.sideways * ticksPerInch, 0.15);

        // Without their cables, all is as it was.
        SimHardware unplugged = new SimHardware(new SimConfig(), 1);
        unplugged.encoderCables = new int[] {-1, -1, -1, -1};
        RobotCalibration tuned = TestRobot.tune(new TestRobot(false, false), unplugged).result();
        assertNotNull(tuned);
        assertNull(tuned.pods.driveWheels);
    }
}
