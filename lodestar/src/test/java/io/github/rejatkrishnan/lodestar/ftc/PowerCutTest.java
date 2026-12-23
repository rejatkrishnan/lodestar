package io.github.rejatkrishnan.lodestar.ftc;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.PodCalibration;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.lang.reflect.Proxy;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import org.junit.Test;

/**
 * A plug that loosens for a moment cuts the power of a Pinpoint. When it is back, it has forgotten which way its wheels
 * count and where they are, and its gyro has calibrated while the robot turned. A robot that believed it would run away.
 */
public class PowerCutTest {
    private static final OdometryPod POD = OdometryPod.GOBILDA_4_BAR;
    private static final double MM = 25.4;

    private SimHardware hardware;
    private Pinpoint pinpoint;
    private LodestarRobot robot;
    private PinpointOdometry odometry;

    /** Answers like the real one, going by the wheels of the simulated robot. */
    private final class Pinpoint {
        private double cutUntil = -1, readyAt, readAt;
        private double x, y, heading, tooMuch, before;
        private double ticksPerMm, offsetX, offsetY;
        private boolean xReversed, yReversed;
        private double xTicks, yTicks, xStart, yStart;
        private int commands;

        void cutPower(double seconds) {
            cutUntil = hardware.sim.seconds() + seconds;
            ticksPerMm = 13.2629;
            offsetX = offsetY = x = y = heading = tooMuch = 0;
            xReversed = yReversed = false;
            xStart = xWheel();
            yStart = yWheel();
            xTicks = yTicks = 0;
            calibrate(cutUntil);
        }

        private void calibrate(double from) {
            readyAt = from + 0.25;
            before = hardware.pods.gyro();
        }

        private double xWheel() {
            return hardware.pods.forward() * POD.ticksPerInch;
        }

        private double yWheel() {
            return hardware.pods.strafe() * POD.ticksPerInch;
        }

        private double lastGyro, speedX, speedY, speedTurn;

        /** Adds up how the robot moved since the last time. */
        private void count() {
            double now = hardware.sim.seconds(), dt = now - readAt, gyro = hardware.pods.gyro();
            readAt = now;
            double xNow = xWheel() - xStart, yNow = yWheel() - yStart;
            if (now < readyAt) {
                tooMuch = (gyro - before) / 0.25; // what it takes for standing still
            } else {
                double turn = gyro - lastGyro - tooMuch * dt;
                double ahead = (xNow - xTicks) / ticksPerMm * (xReversed ? -1 : 1) + offsetX * turn;
                double left = (yNow - yTicks) / ticksPerMm * (yReversed ? -1 : 1) - offsetY * turn;
                double c = Math.cos(heading + turn / 2), s = Math.sin(heading + turn / 2);
                double goneX = ahead * c - left * s, goneY = ahead * s + left * c;
                x += goneX;
                y += goneY;
                heading += turn;
                if (dt > 1e-4) {
                    speedX = goneX / dt;
                    speedY = goneY / dt;
                    speedTurn = turn / dt;
                }
            }
            xTicks = xNow;
            yTicks = yNow;
            lastGyro = gyro;
        }

        byte[] read(int register, int bytes) {
            ByteBuffer b = ByteBuffer.allocate(Math.max(40, bytes)).order(ByteOrder.LITTLE_ENDIAN);
            if (hardware.sim.seconds() >= cutUntil) {
                if (register == 2) b.putInt(3);
                if (register == 15) b.putFloat((float) offsetX);
                if (register == 16) b.putFloat((float) offsetY);
                if (register == 18) {
                    count();
                    b.putInt(hardware.sim.seconds() < readyAt ? 2 : 1).putInt(700);
                    b.putInt((int) xTicks).putInt((int) yTicks);
                    b.putFloat((float) x).putFloat((float) y).putFloat((float) heading);
                    b.putFloat((float) speedX).putFloat((float) speedY).putFloat((float) speedTurn);
                }
            }
            byte[] out = new byte[bytes];
            System.arraycopy(b.array(), 0, out, 0, bytes);
            return out;
        }

        void write(int register, byte[] bytes) {
            if (hardware.sim.seconds() < cutUntil) return;
            ByteBuffer b = ByteBuffer.wrap(bytes).order(ByteOrder.LITTLE_ENDIAN);
            if (register == 14) ticksPerMm = b.getFloat();
            if (register == 15) offsetX = b.getFloat();
            if (register == 16) offsetY = b.getFloat();
            if (register != 4) return;
            int command = b.getInt();
            commands |= command;
            if (command == 1) calibrate(hardware.sim.seconds());
            if (command == 2) x = y = heading = tooMuch = 0;
            if (command == 4 || command == 8) yReversed = command == 4;
            if (command == 16 || command == 32) xReversed = command == 16;
        }

        GoBildaPinpointDriver driver() {
            return new GoBildaPinpointDriver((I2cDeviceSynchSimple) Proxy.newProxyInstance(
                    getClass().getClassLoader(), new Class<?>[] {I2cDeviceSynchSimple.class}, (proxy, method, a) -> {
                        if (method.getName().equals("read")) return read((int) a[0], (int) a[1]);
                        if (method.getName().equals("write")) write((int) a[0], (byte[]) a[1]);
                        Class<?> type = method.getReturnType();
                        return type == boolean.class ? (Object) false : type == int.class ? (Object) 0 : null;
                    }), true);
        }
    }

    private void begin() {
        hardware = new SimHardware(new SimConfig(), 5);
        pinpoint = new Pinpoint();
        hardware.pods.strafeReversed = hardware.pods.forwardReversed = true;
        RobotCalibration tuned = TestRobot.tunedOnce();
        PodCalibration pods = new PodCalibration(3.2, 0, -4.1, true, false, true);
        hardware.saveCalibration(tuned.withDrive(tuned.motorReversed, pods, tuned.model));
        connect();
        robot.drive.setPose(Pose.ZERO);
    }

    private void connect() {
        robot = new LodestarRobot() {
            {
                motors("fl", "fr", "bl", "br");
                odometry("Pinpoint", (h, c) -> odometry = new PinpointOdometry(pinpoint.driver(), POD, c.pods, h.clock()));
                hideDashboard();
            }
        };
        robot.connect(hardware);
    }

    private void loop() {
        robot.loop();
        hardware.advance(0.01);
    }

    private void run(Command command, double seconds) {
        robot.run(command);
        double limit = hardware.sim.seconds() + seconds;
        while (robot.scheduler().isRunning(command) && hardware.sim.seconds() < limit) loop();
        assertFalse(command + " took too long", robot.scheduler().isRunning(command));
    }

    private void isRight(double inches, double degrees) {
        assertEquals("position", 0, robot.pose().distanceTo(hardware.truePose()), inches);
        assertEquals("heading", 0, robot.pose().headingErrorDegrees(hardware.truePose()), degrees);
    }

    @Test
    public void drivesLikeAnyOther() {
        begin();
        run(robot.drive.follow(Path.from(0, 0, 0).curveTo(40, 0, 40, 30).turnTo(120).build()), 5);
        isRight(0.6, 1);
        assertNull(odometry.problem());
    }

    /** It stops, sets the Pinpoint up again, and then drives the rest of the path. */
    @Test
    public void finishesThePathAfterAPowerCut() {
        for (double seconds : new double[] {0.02, 0.1, 0.4}) {
            for (int loops = 20; loops < 90; loops += 10) {
                String when = seconds + " s after " + loops + " loops: ";
                begin();
                Command go = robot.drive.follow(Path.from(0, 0, 0).curveTo(40, 0, 40, 30).turnTo(120).build());
                robot.run(go);
                for (int i = 0; i < loops; i++) loop();
                pinpoint.cutPower(seconds);
                double cutAt = hardware.sim.seconds();
                while (robot.scheduler().isRunning(go)) {
                    loop();
                    assertTrue(when + "it ran away", hardware.sim.trueVelocity().speed() < 45);
                    assertTrue(when + "it took too long", hardware.sim.seconds() < cutAt + 3.5);
                }
                assertFalse(when + "it gave up", robot.drive.follower().gaveUp());
                assertTrue(odometry.problem(), odometry.problem().contains("lost its power"));
                isRight(5, 1);
            }
        }
    }

    /** Autonomous is cut off in the middle of a drive, and the robot rolls on before driver control starts. */
    private void startDriverControl(Runnable meanwhile) {
        begin();
        robot.run(robot.drive.goTo(40, 30, 120));
        for (int i = 0; i < 60; i++) loop();
        robot.close();
        for (int i = 0; i < 200; i++) {
            hardware.advance(0.01);
            pinpoint.count();
        }
        meanwhile.run();
        connect();
        robot.drive.resume(180);
    }

    @Test
    public void driverControlStartsWhereTheRobotReallyIs() {
        startDriverControl(() -> {});
        assertTrue("it hardly rolled on", odometry.movedMeanwhile().distanceTo(Pose.ZERO) > 3);
        isRight(0.6, 0.8);
        for (int i = 0; i < 20; i++) loop();
        isRight(0.6, 0.8);
    }

    /** Then nobody knows how far the robot has moved since, and the last position is the best there is. */
    @Test
    public void aPinpointThatCountsFromZeroSaysNothingAboutTheTimeBefore() {
        startDriverControl(() -> pinpoint.cutPower(0));
        assertNull("it lost its power", odometry.movedMeanwhile());
        startDriverControl(() -> pinpoint.write(4, new byte[] {2, 0, 0, 0}));
        assertNull("another program set it to zero", odometry.movedMeanwhile());
        isRight(15, 20);
    }

    /** The driver feels in the gamepad that something is wrong, and can go on driving. */
    @Test
    public void tellsTheDriver() {
        begin();
        LodestarTeleOp driving = new LodestarTeleOp() {
            {
                gamepad1 = new Gamepad();
                use(PowerCutTest.this.robot);
            }

            @Override
            protected void bindings() {
                driveWith(gamepad1);
            }
        };
        driving.prepare();
        robot.drive.setPose(Pose.ZERO);
        driving.startPressed();
        driving.gamepad1.left_stick_y = -0.5f;
        for (int i = 0; i < 50; i++) {
            driving.tick();
            hardware.advance(0.01);
        }
        assertFalse(driving.gamepad1.isRumbling());
        pinpoint.cutPower(0.05);
        for (int i = 0; i < 100; i++) {
            driving.tick();
            hardware.advance(0.01);
        }
        assertTrue(driving.gamepad1.isRumbling());
        assertTrue("it stopped", hardware.sim.trueVelocity().speed() > 10);

        // As soon as the driver lets it stand still, it is all right again.
        driving.gamepad1.left_stick_y = 0;
        for (int i = 0; i < 150; i++) {
            driving.tick();
            hardware.advance(0.01);
        }
        assertFalse(robot.drive.isBlind());
        assertEquals(0, robot.pose().headingErrorDegrees(hardware.truePose()), 1);
    }

    /** A bad plug fails for a moment every now and then, without a power cut. That must not stop anything. */
    @Test
    public void aFailedReadIsNoPowerCut() {
        begin();
        Command go = robot.drive.follow(Path.from(0, 0, 0).curveTo(40, 0, 40, 30).turnTo(120).build());
        robot.run(go);
        for (int i = 0; robot.scheduler().isRunning(go); i++) {
            assertTrue("took too long", i < 500);
            pinpoint.cutUntil = i % 13 < 2 ? hardware.sim.seconds() + 0.005 : -1;
            loop();
            assertFalse(robot.drive.isBlind());
        }
        pinpoint.cutUntil = -1;
        for (int i = 0; i < 20; i++) loop();
        isRight(0.6, 1);
        assertNull(odometry.problem());
    }
}
