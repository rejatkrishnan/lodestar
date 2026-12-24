package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.localization.PodCalibration;
import io.github.rejatkrishnan.lodestar.localization.WheelOdometry;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import java.util.function.DoubleSupplier;
import org.junit.Test;

/**
 * A loose cable, a sensor that restarts and a program that is stopped must never make the robot lurch. These robots don't know how the
 * encoders of their drive motors count, because nobody has plugged them in. {@link StandInTest} is about the others.
 */
public class LostReadingTest {
    private static final Pose START = Pose.of(-40, -20, 0);

    private final List<String> warnings = new ArrayList<>();
    private SimHardware hardware;
    private LodestarRobot robot;

    private static final class Kind extends LodestarRobot {
        Kind(int wheels) {
            motors("fl", "fr", "bl", "br");
            if (wheels == 2) twoWheels("forward", "strafe", OdometryPod.GOBILDA_4_BAR);
            else if (wheels == 3) threeWheels("left", "right", "strafe", OdometryPod.GOBILDA_4_BAR);
            else pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            hideDashboard();
        }
    }

    /** @param wheels 0 for a Pinpoint, or how many odometry wheels are plugged into the hubs */
    private void begin(int wheels) {
        hardware = new SimHardware(new SimConfig(), 5);
        RobotCalibration tuned = TestRobot.tunedOnce();
        PodCalibration pods = tuned.pods.with(null);
        if (wheels == 3) pods = new PodCalibration(3.2, -5.6, -4.1, false, false, false);
        hardware.saveCalibration(tuned.withDrive(tuned.motorReversed, pods, tuned.model));
        hardware.place(START);
        robot = new Kind(wheels);
        robot.connect(hardware);
        robot.drive.setPose(START);
    }

    private static Path sCurve() {
        return Path.from(START).curveTo(0, -20, 0, 0).curveTo(0, 20, 40, 20).turnTo(120).build();
    }

    /** Drives the path, and returns the largest change of a motor's power from one loop to the next. */
    private double drive(Random random, double lossesPerSecond) {
        Path path = sCurve();
        Command follow = robot.drive.follow(path);
        robot.run(follow);
        double[] before = new double[4];
        double jump = 0, began = hardware.sim.seconds(), arrived = Double.NaN;
        while (Double.isNaN(arrived) || hardware.sim.seconds() < arrived + 0.5) {
            if (random.nextDouble() < lossesPerSecond * 0.012) hardware.loseOdometry(0.001 + 0.03 * random.nextDouble());
            robot.loop();
            double[] now = robot.drive.lastPowers();
            for (int i = 0; i < 4; i++) {
                if (hardware.sim.seconds() > began + 0.1) jump = Math.max(jump, Math.abs(now[i] - before[i]));
                before[i] = now[i];
            }
            hardware.advance(0.012);
            double stray = Math.abs(robot.drive.follower().positionError());
            if (robot.drive.follower().distanceRemaining() > 1) assertTrue("strayed " + stray + " in", stray < 0.8);
            if (Double.isNaN(arrived) && !robot.scheduler().isRunning(follow)) arrived = hardware.sim.seconds();
            assertTrue("took too long", hardware.sim.seconds() < began + 8);
        }
        assertEquals(0, hardware.sim.truePose().distanceTo(path.end()), 0.8);
        assertEquals(0, hardware.sim.truePose().headingErrorDegrees(path.end()), 2);
        return jump;
    }

    @Test
    public void failedReadingsDoNotDisturbAPath() {
        for (int wheels : new int[] {0, 2, 3}) {
            for (int run = 0; run < 4; run++) {
                begin(wheels);
                double jump = drive(new Random(run), 6);
                // A robot that brakes leans on its front wheels, so those get much more power than the others.
                assertTrue(wheels + " wheels: the power jumped by " + jump, jump < 1.6);
                assertFalse(robot.drive.follower().gaveUp());
            }
        }
    }

    /** A sensor that loses power for a moment starts again from zero. */
    @Test
    public void carriesOnWhenTheSensorRestarts() {
        for (int wheels : new int[] {0, 2, 3}) {
            begin(wheels);
            Path path = sCurve();
            Command follow = robot.drive.follow(path);
            robot.run(follow);
            boolean restarted = false;
            while (robot.scheduler().isRunning(follow)) {
                if (!restarted && robot.pose().distanceTo(START) > 45) {
                    hardware.restartOdometry();
                    restarted = true;
                }
                robot.loop();
                hardware.advance(0.012);
                assertTrue("took too long", hardware.sim.seconds() < 8);
            }
            assertTrue(restarted);
            // The tenth of a second it takes to be sure costs a little accuracy, and nothing worse.
            assertEquals(wheels + " wheels", 0, hardware.sim.truePose().distanceTo(path.end()), 9);
            assertEquals(wheels + " wheels", 0, hardware.sim.truePose().headingErrorDegrees(path.end()), 12);
        }
    }

    @Test
    public void stopsWhenItNoLongerKnowsWhereItIs() {
        for (int wheels : new int[] {0, 2, 3}) {
            begin(wheels);
            Command follow = robot.drive.follow(sCurve());
            robot.run(follow);
            while (robot.pose().distanceTo(START) < 30) {
                robot.loop();
                hardware.advance(0.012);
            }
            hardware.loseOdometry(60);
            double lost = hardware.sim.seconds();
            while (hardware.sim.seconds() < lost + 2.2) {
                robot.loop();
                hardware.advance(0.012);
            }
            assertTrue(robot.drive.isBlind());
            assertEquals("it kept driving", 0, hardware.sim.trueVelocity().speed(), 0.5);
            for (double power : robot.drive.lastPowers()) assertEquals(0, power, 0);
            assertFalse("the autonomous would wait forever", robot.scheduler().isRunning(follow));
            assertTrue(robot.drive.follower().gaveUp());
            // It can drive again as soon as the sensor is back.
            hardware.loseOdometry(0);
            Pose here = robot.pose();
            Command back = robot.drive.goTo(here.x - 10, here.y, here.headingDegrees());
            for (int i = 0; i < 20; i++) {
                robot.loop();
                hardware.advance(0.012);
            }
            assertFalse(robot.drive.isBlind());
            robot.run(back);
            while (robot.scheduler().isRunning(back)) {
                robot.loop();
                hardware.advance(0.012);
                assertTrue("took too long", hardware.sim.seconds() < lost + 7);
            }
            assertFalse(robot.drive.follower().gaveUp());
        }
    }

    /** Holds the sticks for some seconds. */
    private void sticks(double[] sticks, double forward, double turn, double seconds) {
        sticks[0] = forward;
        sticks[1] = turn;
        for (double t = 0; t < seconds; t += 0.012) {
            robot.loop();
            hardware.advance(0.012);
        }
    }

    /** Drives by hand, loses the odometry, and turns. Returns which way the robot goes when the driver pushes ahead. */
    private double byHand(int wheels, boolean gyroWorks) {
        begin(wheels);
        warnings.clear();
        robot = new Kind(wheels);
        robot.connect((RobotHardware) Proxy.newProxyInstance(getClass().getClassLoader(),
                new Class<?>[] {RobotHardware.class}, (proxy, method, a) -> {
                    if (method.getName().equals("warn")) {
                        warnings.add((String) a[0]);
                        return null;
                    }
                    if (method.getName().equals("gyro") && !gyroWorks) return (DoubleSupplier) () -> Double.NaN;
                    return method.invoke(hardware, a);
                }));
        robot.drive.setPose(START);
        double[] sticks = new double[2];
        robot.run(robot.drive.sticks(() -> sticks[0], () -> 0, () -> sticks[1]).driverFacing(90));
        sticks(sticks, 0.8, 0, 0.5);
        hardware.loseOdometry(60);
        sticks(sticks, 0, 0.8, 0.9);
        sticks(sticks, 0, 0, 0.5);
        Pose from = hardware.sim.truePose();
        sticks(sticks, 0.8, 0, 0.7);
        assertTrue(robot.drive.isBlind());
        Pose to = hardware.sim.truePose();
        return Math.toDegrees(Math.atan2(to.y - from.y, to.x - from.x));
    }

    /** "Forward" stays away from the driver, however the robot turns. The hub has a gyro of its own for that. */
    @Test
    public void aDriverCanGoOnWithoutOdometry() {
        for (int wheels : new int[] {0, 2, 3}) {
            assertEquals(wheels + " wheels", 90, byHand(wheels, true), 12);
            assertEquals(warnings.toString(), 1, warnings.size());

            // Once the odometry is back, it knows which way the robot faces.
            hardware.loseOdometry(0);
            for (int i = 0; i < 20; i++) {
                robot.loop();
                hardware.advance(0.012);
            }
            assertFalse(robot.drive.isBlind());
            assertEquals(wheels + " wheels", 0, robot.pose().headingErrorDegrees(hardware.sim.truePose()), 2);
        }
    }

    @Test
    public void withoutAnyGyroForwardIsTheRobotsOwnFront() {
        double way = byHand(0, false), front = hardware.sim.truePose().headingDegrees();
        assertTrue("it did not turn", Math.abs(front) > 60);
        assertEquals(0, Math.IEEEremainder(way - front, 360), 12);
        assertEquals(warnings.toString(), 2, warnings.size());
        assertTrue(warnings.toString(), warnings.get(1).contains("robot's own front"));
    }

    /** Two wheels alone cannot tell that the robot turns. If it believed them, it might turn round and round. */
    @Test
    public void stopsWhenTheGyroOfTwoWheelsFails() {
        hardware = new SimHardware(new SimConfig(), 5);
        RobotCalibration tuned = TestRobot.tunedOnce();
        hardware.saveCalibration(tuned.withDrive(tuned.motorReversed, tuned.pods.with(null), tuned.model));
        hardware.place(START);
        double[] failsAt = {1e9};
        robot = new LodestarRobot() {
            {
                motors("fl", "fr", "bl", "br");
                odometry("two wheels", (h, c) -> WheelOdometry.twoWheels(hardware.pods::forward, hardware.pods::strafe,
                        () -> hardware.sim.seconds() > failsAt[0] ? Double.NaN : hardware.pods.gyro(), c.pods, h.clock()));
                hideDashboard();
            }
        };
        robot.connect(hardware);
        robot.drive.setPose(START);
        robot.run(robot.drive.follow(sCurve()));
        while (robot.pose().distanceTo(START) < 50) {
            robot.loop();
            hardware.advance(0.012);
        }
        double heading = hardware.sim.truePose().headingDegrees();
        failsAt[0] = hardware.sim.seconds();
        while (hardware.sim.seconds() < failsAt[0] + 1.2) {
            robot.loop();
            hardware.advance(0.012);
        }
        assertTrue(robot.drive.isBlind());
        assertEquals("it kept driving", 0, hardware.sim.trueVelocity().speed(), 0.5);
        assertEquals("it kept turning", 0, hardware.sim.trueVelocity().omega, 0.05);
        assertEquals(heading, hardware.sim.truePose().headingDegrees(), 90);
    }

    /** Once STOP is pressed the SDK interrupts the program, and hands over zeros instead of readings. */
    @Test
    public void doesNothingOnceTheProgramIsStopped() {
        begin(0);
        robot.run(robot.drive.follow(sCurve()));
        while (robot.pose().distanceTo(START) < 30) {
            robot.loop();
            hardware.advance(0.012);
        }
        Pose before = robot.pose();
        double[] powers = robot.drive.lastPowers().clone();
        hardware.restartOdometry();
        Thread.currentThread().interrupt();
        try {
            robot.loop();
        } finally {
            Thread.interrupted();
        }
        for (int i = 0; i < 4; i++) assertEquals("it acted on zeros", powers[i], robot.drive.lastPowers()[i], 0);
        // Driver control starts from the remembered position.
        assertEquals(0, Drive.rememberedPose(10).distanceTo(before), 1e-9);
    }
}
