package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.Locale;
import java.util.Random;
import org.junit.Test;

/**
 * Something else keeps the robot's app busy, just when it reads the encoders of a hub. Then nobody knows exactly when that was, and a wheel
 * seems to be a lot faster or slower than it is.
 */
public class HeldUpTest {
    private static final Pose START = Pose.of(-50, -20, 0);
    private static final Path PATH = Path.from(START).curveTo(0, -30, 0, 10).curveTo(0, 40, 50, 30).turnTo(90).build();
    private static final int DAYS = 12;

    private enum Wheels {
        TWO("left", "strafe"),
        THREE("left", "right", "strafe"),
        DRIVE_MOTORS("fl", "fr", "bl", "br");

        final String[] ports;

        Wheels(String... ports) {
            this.ports = ports;
        }
    }

    private static final class Bot extends LodestarRobot {
        Bot(Wheels wheels) {
            motors("fl", "fr", "bl", "br");
            if (wheels == Wheels.TWO) twoWheels("left", "strafe", OdometryPod.GOBILDA_4_BAR);
            if (wheels == Wheels.THREE) threeWheels("left", "right", "strafe", OdometryPod.GOBILDA_4_BAR);
            if (wheels == Wheels.DRIVE_MOTORS) driveEncoders();
            size(17, 17);
            hideDashboard();
        }
    }

    /**
     * How often in a second a wheel gets a lot more or less power and has it back in the next loop, how many seconds the robot takes, how many
     * inches it is off its path, and how far a power jumps from one loop to the next.
     */
    private static double[] drive(Wheels wheels, RobotCalibration tuned, int day, double share) {
        TestRobot.restartApp();
        SimHardware hardware = new SimHardware(new SimConfig(), day);
        hardware.expansionHub.plugIn(wheels.ports);
        hardware.saveCalibration(tuned);
        hardware.place(START);
        Bot robot = new Bot(wheels);
        robot.connect(hardware);
        robot.drive.setPose(START);
        while (!robot.loopBeforeStart(true)) hardware.advance(0.010);
        robot.started(false);
        Command drive = robot.drive.follow(PATH);
        robot.run(drive);
        Vec2[] points = PATH.points(400);
        Random random = new Random(day);
        double[] last = new double[4], before = new double[4];
        double began = hardware.sim.seconds(), furthest = 0, jump = 0;
        int flips = 0;
        while (robot.scheduler().isRunning(drive)) {
            if (random.nextDouble() < share) {
                double late = 0.003 + 0.007 * random.nextDouble();
                if (random.nextBoolean()) hardware.expansionHub.holdUp(late, 0);
                else hardware.expansionHub.holdUp(0, late);
            }
            robot.loop();
            double[] powers = robot.drive.lastPowers();
            for (int i = 0; i < 4; i++) {
                double there = last[i] - before[i], back = powers[i] - last[i];
                if (Math.abs(there) > 0.3 && Math.abs(back) > 0.3 && there * back < 0) flips++;
                jump = Math.max(jump, Math.abs(back));
                before[i] = last[i];
                last[i] = powers[i];
            }
            hardware.advance(0.010);
            Pose at = hardware.truePose();
            double off = 99;
            for (Vec2 point : points) off = Math.min(off, Math.hypot(point.x - at.x, point.y - at.y));
            furthest = Math.max(furthest, off);
            assertTrue(hardware.sim.seconds() < began + 6);
        }
        assertEquals(robot.problems().toString(), 0, robot.problems().size());
        assertEquals("a dead motor", -1, robot.drive.follower().deadMotor());
        robot.close();
        double seconds = hardware.sim.seconds() - began;
        return new double[] {flips / seconds, seconds, furthest, jump};
    }

    private static double[] average(Wheels wheels, RobotCalibration tuned, double share) {
        double[] all = new double[4];
        for (int day = 0; day < DAYS; day++) {
            double[] one = drive(wheels, tuned, 100 + 37 * day, share);
            for (int k = 0; k < 3; k++) all[k] += one[k] / DAYS;
            all[3] = Math.max(all[3], one[3]);
        }
        return all;
    }

    /** Before the robot knew better, some wheels went from full power ahead to full power back, and it lost 0.08 seconds on this path. */
    @Test
    public void wheelsHardlyTwitchForIt() {
        for (Wheels wheels : Wheels.values()) {
            RobotCalibration tuned = TestRobot.tune(new Bot(wheels), new SimHardware(new SimConfig(), 1)).result();
            double[] usual = average(wheels, tuned, 0), busy = average(wheels, tuned, 0.05);
            System.out.printf(Locale.US, "%s: %.3f s, %.2f in off, a wheel twitches %.1f times a second. When one reading in 20 takes longer: "
                    + "%.3f s, %.2f in, %.1f times%n", wheels, usual[1], usual[2], usual[0], busy[1], busy[2], busy[0]);
            assertTrue(wheels + ": twitches " + usual[0] + " and " + busy[0] + " times", usual[0] < 12.5 && busy[0] < 15);
            assertEquals(wheels + ": seconds", usual[1], busy[1], 0.03);
            assertEquals(wheels + ": inches off the path", usual[2], busy[2], 0.03);
            assertTrue(wheels + ": a power jumped by " + busy[3], busy[3] < 1.1);
        }
    }

    /**
     * Right after somebody has switched the robot on, a loop can take a quarter of a second, because the app still loads code. When that
     * happens just as the robot sets off, it stands longer than it should. It must neither take its cables for mixed up nor give up its path.
     */
    @Test
    public void anAppThatHangsIsNoReasonToTestTheCables() {
        for (boolean encoders : new boolean[] {false, true}) {
            RobotCalibration tuned = encoders ? TestRobot.tune(new Bot(Wheels.DRIVE_MOTORS), new SimHardware(new SimConfig(), 1)).result()
                    : TestRobot.tunedOnce();
            for (double hangs : new double[] {0.05, 0.08, 0.12, 0.16, 0.2, 0.24, 0.3, 0.6, 1.2}) {
                for (int day = 0; day < 4; day++) {
                    TestRobot.restartApp();
                    SimHardware world = new SimHardware(new SimConfig(), 50 + day);
                    world.saveCalibration(tuned);
                    world.place(START);
                    SlowHub hub = new SlowHub(world);
                    LodestarRobot robot = encoders ? new Bot(Wheels.DRIVE_MOTORS) : new TestRobot(false, false);
                    robot.connect(hub.hardware);
                    robot.drive.setPose(START);
                    while (!robot.loopBeforeStart(true)) world.advance(0.010);
                    robot.started(false);
                    Command drive = robot.drive.follow(PATH);
                    robot.run(drive);
                    hub.hangBeforePowers(hangs);
                    double began = world.sim.seconds();
                    while (robot.scheduler().isRunning(drive)) {
                        robot.loop();
                        world.advance(0.010);
                        assertTrue("still on its way", world.sim.seconds() < began + 7);
                    }
                    String about = String.format(Locale.US, "%s hangs for %.2f s on day %d", encoders ? "drive motors" : "Pinpoint", hangs, day);
                    assertEquals(about + ": tests of its cables", 0, robot.drive.cables.tests());
                    assertEquals(about + ": inches from the end", 0, world.truePose().distanceTo(PATH.end()), encoders ? 3 : 0.5);
                    assertEquals(about + ": " + robot.problems(), 0, robot.problems().size());
                    robot.close();
                }
            }
        }
    }

    /** A Pinpoint measures its speed by itself, with a clock of its own. */
    @Test
    public void onlyWheelsOnAHubHaveThatProblem() {
        for (boolean wheels : new boolean[] {true, false}) {
            TestRobot robot = new TestRobot(wheels, false);
            SimHardware hardware = new SimHardware(new SimConfig(), 3);
            robot.connect(hardware);
            for (int i = 0; i < 10; i++) {
                robot.loopBeforeStart(false);
                hardware.advance(0.010);
            }
            assertEquals(wheels ? 0.12 : 0, robot.drive.odometry().blur(), wheels ? 0.03 : 0);
            robot.close();
        }
    }
}
