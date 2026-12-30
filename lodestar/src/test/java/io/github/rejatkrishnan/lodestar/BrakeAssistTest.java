package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.plan.BrakeAssist;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.season.Game;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.Arrays;
import java.util.Random;
import org.junit.Test;

/** Somebody drives by hand, and right to what stands on the field. The robot must not hit it hard. */
public class BrakeAssistTest {
    private static final double LENGTH = 17, WIDTH = 15;

    private SimHardware world;
    private TestRobot robot;
    private double forward, left, turn; // the sticks

    /** @param from where it really is, or null if the robot doesn't know where it is */
    private void start(boolean assisted, Pose at, boolean knows, long seed) {
        TestRobot.restartApp();
        world = new SimHardware(new SimConfig(), seed);
        world.saveCalibration(TestRobot.tunedOnce());
        world.sim.walls(Game.FIELD_WALL, LENGTH, WIDTH);
        world.place(at);
        robot = new TestRobot(false, false) {{ size(LENGTH, WIDTH); noCableCheck(); }};
        robot.connect(world);
        while (!robot.loopBeforeStart(true)) world.advance(0.010);
        if (knows) robot.drive.setPose(at);
        else robot.drive.setHeading(at.headingDegrees());
        robot.started(false);
        Drive.StickDrive sticks = robot.drive.sticks(() -> forward, () -> left, () -> turn).driverFacing(90);
        robot.run(assisted ? sticks.brakesForObstacles() : sticks);
    }

    private void loop() {
        robot.loop();
        world.advance(0.010);
    }

    /** How fast a part of the robot is when it first touches something, in inches per second. 0 if it never does. */
    private double hits(double seconds) {
        double before = clearance();
        for (double end = world.sim.seconds() + seconds; world.sim.seconds() < end; ) {
            loop();
            double now = clearance();
            if (now < 0 && before >= 0) return (before - now) / 0.010;
            before = now;
        }
        return 0;
    }

    private double clearance() {
        double least = 99;
        for (Obstacle each : robot.obstacles()) least = Math.min(least, each.clearance(world.truePose(), LENGTH, WIDTH));
        return least;
    }

    @Test
    public void doesNotRamTheFrame() {
        forward = 1;
        start(false, Pose.of(-10, -62, 90), true, 1);
        double hard = hits(2);
        start(true, Pose.of(-10, -62, 90), true, 1);
        double soft = hits(4);
        assertTrue("without it " + hard, hard > 45);
        assertTrue("it still gets there, at a crawl: " + soft, soft > 3 && soft < 13);
    }

    /** It loses only the part of its speed that goes toward the frame. */
    @Test
    public void slidesAlongTheFrame() {
        forward = left = 0.75;
        start(true, Pose.of(18, -48, 90), true, 1);
        while (clearance() > 2.5) loop();
        for (int i = 0; i < 10; i++) loop();
        Twist fast = world.sim.trueVelocity().rotate(world.truePose().heading);
        assertTrue("along the frame: " + fast, fast.vx < -25);
        assertTrue("toward it: " + fast, fast.vy < 14);
        assertTrue("it is still at the frame", world.truePose().x > -20);
    }

    @Test
    public void isAsFastAsBeforeWhereNothingIsInTheWay() {
        double[] seconds = new double[2];
        for (int i = 0; i < 2; i++) {
            forward = 0;
            left = -1;
            start(i == 1, Pose.of(-50, 0, 0), true, 1); // through under the HIVE
            while (world.truePose().x < 50) loop();
            seconds[i] = world.sim.seconds();
            left = 0;
        }
        assertEquals(seconds[0], seconds[1], 0.02);
    }

    /** Close beside the end of the frame, or a FLOWER, a driver goes on at full speed. Only right beside it the robot may touch it. */
    @Test
    public void passesThingsAtFullSpeed() {
        for (double inches : new double[] {0, 3, 5, 10}) {
            Obstacle beside = Obstacle.box("box", 14, 8 + inches, 40, 20 + inches); // 6 in ahead of the robot, and so far to its left
            double straight = limit(60, 0, 0, 270, beside).vx(), toward = limit(60, 60, 0, 270, beside).vx();
            if (inches < 1) assertTrue("it could touch that: " + straight, straight < 25);
            else assertEquals(inches + " in beside it", 60, straight, 1e-6);
            if (inches < 4) assertTrue("the driver steers toward that: " + toward, toward < 25);
        }
    }

    /** The corners of a robot that turns come closer, too. */
    @Test
    public void doesNotHitWithItsCorners() {
        forward = 0.6;
        turn = 1;
        start(false, Pose.of(-5, -55, 90), true, 1);
        double hard = hits(2);
        start(true, Pose.of(-5, -55, 90), true, 1);
        double soft = hits(4);
        assertTrue("without it " + hard, hard > 25);
        assertTrue("with it " + soft, soft > 0 && soft < 15);
    }

    /** Whoever does not know where it is must not slow down somewhere. */
    @Test
    public void doesNothingWithoutAPlace() {
        forward = 1;
        start(true, Pose.of(-10, -62, 90), false, 1);
        double hard = hits(2);
        assertTrue("" + hard, hard > 45);
    }

    /** What is left of a wish, for a robot of 16 by 16 inches in the middle that already moves like that. */
    private static BrakeAssist limit(double vx, double vy, double omega, double hardestPush, Obstacle... things) {
        BrakeAssist assist = new BrakeAssist();
        assist.limit(vx, vy, omega, Pose.of(0, 0, 0), new Twist(vx, vy, omega), 16, 16, Arrays.asList(things), hardestPush);
        return assist;
    }

    @Test
    public void aRobotThatTipsEasilyBrakesSooner() {
        Obstacle ahead = Obstacle.box("box", 24, -5, 30, 5); // 16 in away
        assertEquals("sqrt(8^2 + 2 * 120 * (16 - 1.5 - 0.05 * 60))", 53.1, limit(60, 20, 0, 270, ahead).vx(), 0.1);
        assertEquals("sqrt(8^2 + 2 * 0.7 * 60 * (16 - 1.5 - 0.05 * 60))", 32.1, limit(60, 20, 0, 60, ahead).vx(), 0.1);
        assertEquals("not toward it", 20, limit(60, 20, 0, 60, ahead).vy(), 1e-6);
        assertEquals("away from it", -60, limit(-60, 0, 0, 60, ahead).vx(), 0);
    }

    @Test
    public void turnsMoreSlowlyNextToSomething() {
        Obstacle beside = Obstacle.box("box", -5, 10, 5, 30); // the robot's corners reach 11.3 in
        double slow = limit(0, 0, 5, 270, beside).omega();
        assertTrue("" + slow, slow > 0.5 && slow < 2);
        assertEquals(5, limit(0, 0, 5, 270, Obstacle.box("box", -5, 40, 5, 60)).omega(), 0);
    }

    /** What slides off one of two things must not run into the other one. */
    @Test
    public void slowsDownInFrontOfTwoThings() {
        Obstacle right = Obstacle.box("box", 9.5, -5, 30, 5), ahead = Obstacle.circle("circle", -14, 14, 7);
        double c = Math.sqrt(0.5);
        BrakeAssist assist = limit(0, 60, 0, 270, right, ahead);
        assertTrue("toward the circle with " + (assist.vy() - assist.vx()) * c, (assist.vy() - assist.vx()) * c < 8.1);
        assertTrue("toward the box with " + assist.vx(), assist.vx() < 17);
    }

    @Test
    public void neverHitsHardFromAnywhere() {
        Random random = new Random(7);
        int touched = 0;
        double hardest = 0;
        for (int i = 0; i < 60; i++) {
            Pose from = Pose.of(random.nextDouble() * 110 - 55, random.nextDouble() * 110 - 55, random.nextDouble() * 360);
            double angle = random.nextDouble() * 2 * Math.PI;
            forward = Math.cos(angle);
            left = Math.sin(angle);
            turn = random.nextInt(3) == 0 ? random.nextDouble() * 2 - 1 : 0;
            start(true, from, true, 100 + i);
            if (clearance() < 6) continue; // it would begin right there
            double hit = hits(2.5);
            if (hit > 0) touched++;
            hardest = Math.max(hardest, hit);
        }
        assertTrue("it can still touch things: " + touched, touched > 5);
        assertTrue("at " + hardest + " in/s", hardest < 16);
    }
}
