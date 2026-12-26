package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.Gamepad;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.ftc.LodestarTeleOp;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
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
            if (robot.drive.length > 0) when(() -> gamepad1.b).onPress(robot.drive.squareUp());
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
        next(new TestRobot(false, camera ? CameraMount.at(7, 0, 9).pitchUp(40) : null), camera, driverFacing);
    }

    private void next(LodestarRobot next, boolean camera, double driverFacing) {
        robot = next;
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

    /** The robot takes its place from the wall when the driver presses a button. With the stick, the driver has it back at any time. */
    @Test
    public void theDriverTakesOverAtTheWall() {
        Pose stands = Pose.of(56, 20, 3);
        for (double when = 0; when < 1.6; when += 0.1) {
            hardware = new SimHardware(new SimConfig(), 7);
            hardware.saveCalibration(TestRobot.tunedOnce());
            hardware.sim.walls(70.67, 16, 14);
            hardware.place(stands);
            next(new TestRobot(false, null) {
                {
                    size(16, 14);
                }
            }, false, 180);
            robot.drive.setPose(Pose.of(55, 20, 1));
            gamepad.b = true;
            drive(0.1);
            gamepad.b = false;
            drive(when);
            Pose from = hardware.sim.truePose();
            gamepad.left_stick_y = -0.8f; // away from the driver, and from the wall
            drive(0.6);
            gamepad.left_stick_y = 0;
            assertTrue(when + " s: it did not leave", hardware.sim.truePose().x < from.x - 8);
            assertFalse(gamepad.isRumbling());
            drive(0.6);
            assertEquals(0, hardware.sim.trueVelocity().speed(), 0.3);
        }
        // This time it could finish.
        gamepad.b = true;
        drive(0.1);
        gamepad.b = false;
        drive(3);
        assertEquals(70.67 - 8, robot.drive.pose().x, 0.15);
        assertEquals(hardware.sim.truePose().x, robot.drive.pose().x, 0.15);
        assertFalse(gamepad.isRumbling());

        robot.drive.setPose(Pose.of(0, 20, 0));
        gamepad.b = true;
        drive(0.2);
        assertTrue("the driver does not feel it", gamepad.isRumbling());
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

    // ---- How the robot gets from one thing to the next -----------------------------------------------

    private double ahead, left, turning; // what the sticks say. The driver looks along x

    /** Puts the robot down and gives the sticks to a driver. */
    private void drives(Pose standsAt, boolean aims) {
        hardware = new SimHardware(new SimConfig(), 7);
        hardware.saveCalibration(TestRobot.tunedOnce());
        hardware.place(standsAt);
        robot = new TestRobot(false, false);
        robot.connect(hardware);
        while (!robot.loopBeforeStart(true)) hardware.advance(0.010);
        robot.drive.setPose(standsAt);
        robot.started(true);
        ahead = left = turning = 0;
        Drive.StickDrive sticks = robot.drive.sticks(() -> ahead, () -> left, () -> turning).driverFacing(0);
        robot.run(aims ? sticks.aimAt(HIVE) : sticks);
    }

    /** The robot holds its place after a drive, and nobody touches the sticks. As soon as there is something to aim at, it turns there. */
    @Test
    public void beginsToAimWhileItHoldsItsPlace() {
        drives(Pose.of(-40, -40, 90), false);
        Vec2[] point = new Vec2[1];
        robot.scheduler().whenIdle(robot.drive, robot.drive.sticks(() -> 0, () -> 0, () -> 0).driverFacing(0).aimAt(() -> point[0], 0));
        robot.run(robot.drive.goTo(Pose.of(-30, -40, 90)));
        hold(0, 0, 200, NOTHING);
        hardware.sim.bump(0, 30, 0);
        hold(0, 0, 150, NOTHING);
        assertEquals("it holds its place", 0, hardware.truePose().distanceTo(Pose.of(-30, -40, 90)), 0.4);
        point[0] = HIVE;
        hold(0, 0, 150, NOTHING);
        Pose now = hardware.truePose();
        assertEquals(Math.toDegrees(now.angleTo(HIVE)), now.headingDegrees(), 2);
        assertEquals(0, now.distanceTo(Pose.of(-30, -40, 0)), 1);
    }

    /** The button for "my front points away from the driver" only says so. A robot that holds its place after a drive must not turn then. */
    @Test
    public void staysAsItIsWhenSomebodyCorrectsItsHeading() {
        for (double wrong : new double[] {-60, 25, 180}) {
            start(false, Pose.of(50, -40, 180), 90);
            robot.drive.setPose(Pose.of(50, -40, 180 + wrong));
            gamepad.x = true;
            drive(0.1);
            gamepad.x = false;
            drive(3);
            Pose before = hardware.truePose();
            gamepad.back = true;
            drive(0.1);
            gamepad.back = false;
            drive(1);
            assertEquals("off by " + wrong, 0, hardware.truePose().distanceTo(before), 0.3);
            assertEquals("off by " + wrong, 0, Math.IEEEremainder(hardware.truePose().headingDegrees() - before.headingDegrees(), 360), 1.5);
            assertEquals(90, robot.pose().headingDegrees(), 1);
            hardware.sim.bump(0, 30, 0);
            drive(1.5);
            assertEquals("it still holds its place", 0, hardware.truePose().distanceTo(before), 0.4);
        }
    }

    /** Holds the sticks like this for some loops of 10 ms, and runs the check after each of them. */
    private void hold(double ahead, double left, int loops, Runnable check) {
        this.ahead = ahead;
        this.left = left;
        for (int i = 0; i < loops; i++) {
            robot.loop();
            hardware.advance(0.010);
            check.run();
        }
    }

    private static final Runnable NOTHING = () -> {};

    private double speed() {
        return hardware.sim.trueVelocity().speed();
    }

    /** Which way it goes on the field, in degrees. */
    private double way() {
        Twist moves = hardware.sim.trueVelocity().rotate(hardware.sim.truePose().heading);
        return Math.toDegrees(Math.atan2(moves.vy, moves.vx));
    }

    /** Around the HIVE, with a sudden change at each corner. */
    @Test
    public void looksAtItsTargetWhileItDrives() {
        drives(Pose.of(-45, -50, 0), true);
        hold(0, 0, 80, NOTHING);
        double[] off = new double[3]; // sum, number and most
        for (Vec2 corner : new Vec2[] {new Vec2(45, -50), new Vec2(45, 30), new Vec2(-45, 30), new Vec2(-45, -50)}) {
            while (robot.pose().distanceTo(Pose.of(corner.x, corner.y, 0)) > 15) {
                double way = robot.pose().angleTo(corner);
                hold(0.8 * Math.cos(way), 0.8 * Math.sin(way), 1, () -> {
                    Pose at = robot.pose();
                    double degrees = Math.abs(Math.toDegrees(Angles.wrap(at.heading - at.angleTo(HIVE))));
                    off[0] += degrees;
                    off[1]++;
                    off[2] = Math.max(off[2], degrees);
                });
            }
        }
        assertTrue("on average " + off[0] / off[1] + " degrees off", off[0] / off[1] < 0.4);
        assertTrue("at most " + off[2] + " degrees off", off[2] < 3);
    }

    /** A motor that gets a little power rolls on for long. So the robot has to brake when the driver only pulls the stick back halfway. */
    @Test
    public void slowsDownWithTheStick() {
        for (double way : new double[] {0, 40, 90}) {
            double c = Math.cos(Math.toRadians(way)), s = Math.sin(Math.toRadians(way));
            drives(Pose.of(-50 * c, -50 * s, 20), false);
            hold(c, s, 100, NOTHING);
            assertTrue("it hardly moves", speed() > 40);
            Pose from = hardware.sim.truePose();
            hold(0.3 * c, 0.3 * s, 45, NOTHING);
            double slow = goesAt(0.3);
            assertEquals("the way " + way, slow, speed(), 0.25 * slow);
            hold(0, 0, 40, NOTHING);
            assertTrue("still rolling", speed() < 0.5);
        }
    }

    /** The speed that a stick asks for when it is so far out. */
    private double goesAt(double far) {
        double out = (far - 0.04) / 0.96;
        return (0.25 * out + 0.75 * out * out * out) * robot.drive.model().topSpeedForward(hardware.sim.voltage());
    }

    @Test
    public void takesACornerWithTheStick() {
        drives(Pose.of(-45, -30, 70), false);
        hold(1, 0, 90, NOTHING);
        hold(0, 0.8, 45, NOTHING);
        assertEquals("which way it goes", 90, way(), 8);
        hold(-0.8, -0.8, 50, NOTHING);
        assertEquals("which way it goes", -135, way(), 8);
    }

    /** The robot turns fast when the driver takes over. Then it stops turning, and doesn't swing back to where it was at that moment. */
    @Test
    public void doesNotSwingBackWhenTheDriverTakesOver() {
        drives(Pose.of(0, 0, 0), false);
        robot.run(robot.drive.turnTo(170));
        hold(0, 0, 25, NOTHING);
        assertTrue("it hardly turns", hardware.sim.trueVelocity().omega > 3);
        robot.run(robot.drive.sticks(() -> ahead, () -> left, () -> turning).driverFacing(0));
        double[] most = {0};
        hold(0.3, 0, 100, () -> most[0] = Math.max(most[0], hardware.sim.truePose().headingDegrees()));
        double back = most[0] - hardware.sim.truePose().headingDegrees();
        assertTrue("it swings back by " + back + " degrees", back < 2);
    }

    /** What the odometry says makes no sense then, but the robot must not get faster because of it. */
    @Test
    public void aStuckOdometryWheelDoesNotMakeItFaster() {
        for (double way : new double[] {0, 90}) {
            double c = Math.cos(Math.toRadians(way)), s = Math.sin(Math.toRadians(way));
            drives(Pose.of(-45 * c, -45 * s, 0), false);
            hardware.pods.forwardRolls = way == 0 ? 0 : 1;
            hardware.pods.strafeRolls = way == 0 ? 1 : 0;
            double[] most = {0};
            hold(0.7 * c, 0.7 * s, 130, () -> most[0] = Math.max(most[0], speed()));
            assertTrue("it drives at " + most[0] + " instead of " + goesAt(0.7), most[0] < 1.3 * goesAt(0.7));
            assertTrue("it hardly moves: " + speed(), speed() > 0.6 * goesAt(0.7));
        }
    }

    @Test
    public void slidesAlongAWall() {
        drives(Pose.of(55, -45, 0), false);
        hardware.sim.walls(70.5, 18, 18);
        hold(0.5, 0.87, 150, NOTHING);
        assertEquals("it is not at the wall", 61.5, hardware.sim.truePose().x, 0.5);
        assertTrue("it slides at " + speed() + " in/s", speed() > 25);
        hold(-0.5, 0, 50, NOTHING);
        assertTrue("it doesn't get away from the wall", hardware.sim.truePose().x < 58);
    }
}
