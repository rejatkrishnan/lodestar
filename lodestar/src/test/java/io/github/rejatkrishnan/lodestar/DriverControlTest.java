package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.Gamepad;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.ftc.LodestarTeleOp;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import org.junit.Test;

/** Driver control as teams write it, above all when no autonomous ran before it. */
public class DriverControlTest {
    private static final Pose SPOT = Pose.of(44, -30, 150);
    private static final Vec2 HIVE = new Vec2(0, -12.75);

    private SimHardware hardware;
    private LodestarRobot robot;
    private LodestarTeleOp driving;
    private Gamepad gamepad;

    private static final class Driving extends LodestarTeleOp {
        private final LodestarRobot robot;
        private final double facing;

        Driving(LodestarRobot robot, double facing) {
            this.robot = use(robot);
            this.facing = facing;
            gamepad1 = new Gamepad();
        }

        @Override
        protected void bindings() {
            driveWith(gamepad1).driverFacing(facing);
            when(() -> gamepad1.x).onPress(robot.drive.goTo(SPOT));
            when(() -> gamepad1.y).whileHeld(robot.drive.sticks(() -> 0, () -> 0, () -> 0).driverFacing(facing).aimAt(HIVE));
            when(() -> gamepad1.back).onPress(() -> robot.drive.setHeading(facing));
        }
    }

    /** Puts the robot down and starts driver control. */
    private void start(boolean camera, Pose standsAt, double driverFacing) {
        hardware = new SimHardware(new SimConfig(), 7);
        hardware.saveCalibration(TestRobot.tunedOnce());
        hardware.place(standsAt);
        next(camera, driverFacing);
    }

    private void next(boolean camera, double driverFacing) {
        robot = new TestRobot(false, camera ? CameraMount.at(7, 0, 9).pitchUp(40) : null);
        driving = new Driving(robot, driverFacing);
        gamepad = driving.gamepad1;
        robot.connect(hardware);
        if (camera) Biobuzz.lean(hardware.field, false, false);
        driving.prepare();
        for (int i = 0; i < 200; i++) {
            driving.tickBeforeStart();
            hardware.advance(0.010);
        }
        driving.startPressed();
        drive(0.1);
    }

    private void drive(double seconds) {
        for (double end = hardware.sim.seconds() + seconds; hardware.sim.seconds() < end; ) {
            driving.tick();
            hardware.advance(0.010);
        }
    }

    /** Which way the robot really goes when the stick is pushed up, in degrees on the field. */
    private double up() {
        Pose from = hardware.sim.truePose();
        gamepad.left_stick_y = -0.7f;
        drive(0.8);
        gamepad.left_stick_y = 0;
        drive(0.8);
        Pose to = hardware.sim.truePose();
        assertTrue("it hardly moved", to.distanceTo(from) > 8);
        return Math.toDegrees(from.angleTo(new Vec2(to.x, to.y)));
    }

    private static void assertAngle(String what, double expected, double actual) {
        assertEquals(what, 0, Pose.of(0, 0, actual).headingErrorDegrees(Pose.of(0, 0, expected)), 8);
    }

    /** Nobody has said where the robot is, and it cannot find out. Then the way it was put down counts as away from the driver. */
    @Test
    public void upIsWhereTheRobotFacesWhenNobodyKnowsBetter() {
        for (double facing : new double[] {90, -90}) {
            TestRobot.restartApp();
            start(false, Pose.of(20, 10, 35), facing);
            assertEquals(facing, robot.pose().headingDegrees(), 1);
            assertAngle("up", 35, up());
            // Now somebody turns it by hand, faces it away from the driver again and presses BACK.
            gamepad.right_stick_x = 0.6f;
            drive(0.5);
            gamepad.right_stick_x = 0;
            drive(1);
            gamepad.back = true;
            drive(0.1);
            gamepad.back = false;
            assertAngle("up after BACK", hardware.sim.truePose().headingDegrees(), up());
        }
    }

    @Test
    public void upIsAwayFromTheDriverAfterAnAutonomous() {
        TestRobot.restartApp();
        start(false, Pose.of(20, 10, 35), 90);
        robot.drive.setPose(Pose.of(20, 10, 35));
        drive(0.2);
        robot.close();
        next(false, 90);
        assertAngle("the heading", 35, robot.pose().headingDegrees());
        assertAngle("up", 90, up());
    }

    /** Driver control that is stopped and started again goes on as before. A program that tunes a motor has nothing to pass on. */
    @Test
    public void upStaysTheSameWhenDriverControlStartsAgain() {
        TestRobot.restartApp();
        start(false, Pose.of(20, 10, 90), -90);
        gamepad.right_stick_x = 0.7f;
        drive(0.8);
        gamepad.right_stick_x = 0;
        drive(1);
        assertTrue("it hardly turned", Math.abs(hardware.sim.truePose().headingErrorDegrees(Pose.of(0, 0, 90))) > 40);
        robot.close();
        next(false, -90);
        assertAngle("up", 90, up());

        robot.close();
        robot = new TestRobot(false, null);
        robot.connect(hardware);
        for (int i = 0; i < 20; i++) {
            robot.loop();
            hardware.advance(0.010);
        }
        robot.close();
        next(false, -90);
        assertAngle("up", hardware.sim.truePose().headingDegrees(), up());
    }

    /** A team can write its own controller. The wheels do exactly what it says, and stop as soon as it ends. */
    @Test
    public void theWheelsFollowATeamsOwnNumbers() {
        TestRobot.restartApp();
        start(false, Pose.of(0, 0, 0), 90);
        robot.drive.setPose(Pose.of(0, 0, 0));
        Command own = robot.drive.wheelPowers(() -> {
            double push = Math.max(-0.4, Math.min(0.4, 0.08 * (20 - robot.pose().x)));
            return new double[] {push, push, push, push};
        });
        robot.run(own);
        drive(3);
        assertEquals("it did not get there", 20, hardware.sim.truePose().x, 1.5);
        robot.drive.setPose(Pose.of(0, 0, 0));
        drive(0.5);
        assertEquals(0.4, robot.drive.lastPowers()[2], 0);
        robot.scheduler().cancel(own);
        drive(0.02);
        for (double each : robot.drive.lastPowers()) assertEquals(0, each, 0);

        robot.run(robot.drive.wheelPowers(() -> new double[] {0.5, Double.NaN, 3, -0.004}));
        drive(0.02);
        assertArrayEquals(new double[] {0.5, 0, 1, -0.004}, robot.drive.lastPowers(), 0);
        robot.run(robot.drive.goTo(SPOT)); // another command takes over
        drive(4);
        assertTrue("it is at " + robot.pose(), robot.pose().distanceTo(SPOT) < 1);
    }

    /** A robot that does not know where it is must not drive off to a spot on the field. */
    @Test
    public void onlyDrivesToPlacesOnceItKnowsWhereItIs() {
        TestRobot.restartApp();
        Pose stands = Pose.of(50, -44, 60); // it looks past the HIVE
        start(true, stands, 90);
        assertTrue(robot.drive.isLost());
        gamepad.x = true;
        drive(0.2);
        assertTrue("the driver does not feel it", gamepad.isRumbling());
        gamepad.x = false;
        gamepad.y = true;
        drive(1.5);
        gamepad.y = false;
        Pose now = hardware.sim.truePose();
        assertTrue("it drove off to " + now, now.distanceTo(stands) < 0.3 && Math.abs(now.headingErrorDegrees(stands)) < 1);
        assertTrue(robot.drive.isLost());
        assertAngle("up", 60, up());

        gamepad.right_stick_x = -0.5f; // the driver turns it toward the HIVE
        for (int i = 0; i < 300 && robot.drive.isLost(); i++) drive(0.01);
        gamepad.right_stick_x = 0;
        drive(1);
        assertFalse(robot.drive.isLost());
        gamepad.x = true;
        drive(0.2);
        gamepad.x = false;
        drive(3);
        now = hardware.sim.truePose();
        assertTrue("it went to " + now, now.distanceTo(SPOT) < 2 && Math.abs(now.headingErrorDegrees(SPOT)) < 3);
    }

    /**
     * Pushes the sticks and lets go of them only after a second and a half. Returns how the robot moves on the field by then, in in/s.
     *
     * @param far how far the stick is out, and {@code degrees} where it points: 0 is up, away from the driver, and 90 is left
     */
    private Vec2 goes(double far, double degrees, double turn, double speed) {
        hardware = new SimHardware(new SimConfig(), 7);
        hardware.saveCalibration(TestRobot.tunedOnce());
        hardware.place(Pose.of(-20 * Math.cos(Math.toRadians(degrees)), -20 * Math.sin(Math.toRadians(degrees)), 30));
        robot = new TestRobot(false, false);
        robot.connect(hardware);
        while (!robot.loopBeforeStart(true)) hardware.advance(0.010);
        robot.drive.setPose(hardware.sim.truePose());
        robot.started(true);
        double ahead = far * Math.cos(Math.toRadians(degrees)), left = far * Math.sin(Math.toRadians(degrees));
        robot.run(robot.drive.sticks(() -> ahead, () -> left, () -> turn).driverFacing(0).speed(() -> speed));
        for (int i = 0; i < 150; i++) {
            robot.loop();
            hardware.advance(0.010);
        }
        Twist moves = hardware.sim.trueVelocity().rotate(hardware.sim.truePose().heading);
        return new Vec2(moves.vx, moves.vy);
    }

    /** However the robot is turned, and also while it spins. It takes more volts to move it to the side than ahead. */
    @Test
    public void goesWhereTheStickPoints() {
        for (double far : new double[] {0.5, 0.8}) {
            for (double turn : new double[] {0, 0.4, -0.4}) {
                double slowest = 1e9, fastest = 0, sum = 0;
                for (int degrees = 0; degrees < 360; degrees += 15) {
                    Vec2 moves = goes(far, degrees, turn, 1);
                    double off = Math.abs(Math.IEEEremainder(Math.toDegrees(moves.angle()) - degrees, 360));
                    String how = "stick " + far + " out at " + degrees + " degrees, turning " + turn + ": ";
                    assertTrue(how + off + " degrees beside it", off < 8);
                    slowest = Math.min(slowest, moves.norm());
                    fastest = Math.max(fastest, moves.norm());
                    sum += off;
                }
                assertTrue("stick " + far + " out: " + slowest + " to " + fastest + " in/s", fastest < 1.15 * slowest);
                assertTrue("on average " + sum / 24 + " degrees beside the stick", sum / 24 < 5);
            }
        }
    }

    @Test
    public void goesAsFastAsTheStickSays() {
        for (double degrees : new double[] {0, 50, 90, 200}) {
            assertEquals(0.4, goes(1, degrees, 0, 0.4).norm() / robot.drive.model().topSpeedForward(12.5), 0.04);
            assertTrue("a small move of the stick does nothing", goes(0.2, degrees, 0, 1).norm() > 2.5);
        }
    }
}
