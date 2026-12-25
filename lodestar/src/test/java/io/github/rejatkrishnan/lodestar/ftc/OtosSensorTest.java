package io.github.rejatkrishnan.lodestar.ftc;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.hardware.I2cDeviceSynch;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.OtosIO;
import io.github.rejatkrishnan.lodestar.localization.OtosOdometry;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.lang.reflect.Proxy;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import org.junit.Test;

/** Drives with the SDK's own class for an OTOS, on a make-believe sensor that answers byte by byte like the real one. */
public class OtosSensorTest {
    private static final Path PATH = Path.from(0, 0, 0).curveTo(40, 0, 40, 30).turnTo(120).build();

    private SimHardware hardware;
    private Sensor sensor;
    private LodestarRobot robot;

    /** The registers of an OTOS, going by the simulated one. */
    private final class Sensor {
        private static final double METER = 1 / 0.0254;

        private final OtosIO.Reading reading = new OtosIO.Reading();
        private final byte[] offset = {1, 1, 1, 1, 1, 1}; // what another program has left in it
        private int linearScalar = 10, angularScalar = -10;
        private boolean deaf, atOnce;
        private int broken, looks;

        byte[] read(int register, int bytes) {
            byte[] out = new byte[bytes];
            if (deaf || !hardware.otos.read(reading)) return out; // that is what the SDK makes of a failed read
            ByteBuffer b = ByteBuffer.wrap(out).order(ByteOrder.LITTLE_ENDIAN);
            if (register == 0x00) out[0] = 0x5F;
            if (register == 0x06) out[0] = (byte) (hardware.otos.isCalibrating() ? 200 : 0);
            if (register == 0x1F) {
                looks++;
                out[0] = (byte) ((reading.seesFloor ? 0 : 0x02) | broken);
            }
            if (register == 0x20) {
                b.putShort(raw(reading.x / METER, 10)).putShort(raw(reading.y / METER, 10)).putShort(raw(reading.heading, Math.PI));
                b.putShort(raw(reading.vx / METER, 5)).putShort(raw(reading.vy / METER, 5));
                b.putShort(raw(reading.turning, Math.toRadians(2000)));
                b.putShort((short) 7).putShort((short) -20).putShort((short) 0);
            }
            return out;
        }

        private short raw(double value, double full) {
            return (short) Math.rint(value / full * 32768);
        }

        void write(int register, byte[] bytes) {
            if (deaf) return;
            if (register == 0x04) linearScalar = bytes[0];
            if (register == 0x05) angularScalar = bytes[0];
            if (register == 0x06) hardware.otos.calibrate(atOnce);
            if (register == 0x07) hardware.otos.beginAt(0, 0);
            if (register == 0x10) System.arraycopy(bytes, 0, offset, 0, 6);
            if (register != 0x20) return;
            ByteBuffer b = ByteBuffer.wrap(bytes).order(ByteOrder.LITTLE_ENDIAN);
            hardware.otos.beginAt(b.getShort() / 3276.8 * METER, b.getShort() / 3276.8 * METER);
        }

        SparkFunOTOS driver() {
            return new SparkFunOTOS((I2cDeviceSynch) Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[] {I2cDeviceSynch.class},
                    (proxy, method, a) -> {
                        if (method.getName().equals("read")) return read((int) a[0], (int) a[1]);
                        if (method.getName().equals("read8")) return read((int) a[0], 1)[0];
                        if (method.getName().equals("write")) write((int) a[0], (byte[]) a[1]);
                        if (method.getName().equals("write8")) write((int) a[0], new byte[] {(byte) (int) a[1]});
                        Class<?> type = method.getReturnType();
                        return type == boolean.class ? (Object) false : type == int.class ? (Object) 0 : null;
                    }));
        }
    }

    /** @param standIn true if the drive wheels may stand in for the OTOS */
    private void begin(boolean standIn) {
        hardware = new SimHardware(new SimConfig(), 5);
        sensor = new Sensor();
        RobotCalibration tuned = TestRobot.tunedWithOtos();
        hardware.saveCalibration(standIn ? tuned : tuned.withDrive(tuned.motorReversed, tuned.pods.with(null), tuned.model));
        SparkFunOTOS driver = sensor.driver();
        assertTrue(driver.initialize());
        robot = new LodestarRobot() {
            {
                motors("fl", "fr", "bl", "br");
                odometry("OTOS", (h, c) -> {
                    h.otos("sensor_otos", c); // so that the simulated one runs
                    return new OtosOdometry(new FtcOtos(driver, h.clock()), null, c.pods, h.clock());
                });
                hideDashboard();
            }
        };
        sensor.atOnce = true;
        robot.connect(hardware);
        sensor.atOnce = false;
        robot.drive.setPose(Pose.ZERO);
        driver.initialize(); // the hub was gone for a moment, so the SDK counts in degrees again
    }

    private void loops(int loops) {
        for (int i = 0; i < loops; i++) {
            robot.loop();
            hardware.advance(0.01);
        }
    }

    private void finish(Command command, double seconds) {
        double limit = hardware.sim.seconds() + seconds;
        while (robot.scheduler().isRunning(command)) {
            loops(1);
            assertTrue("took too long", hardware.sim.seconds() < limit);
        }
        assertFalse("it gave up", robot.drive.follower().gaveUp());
    }

    private void isRight(double inches, double degrees) {
        assertEquals("position", 0, robot.pose().distanceTo(hardware.truePose()), inches);
        assertEquals("heading", 0, robot.pose().headingErrorDegrees(hardware.truePose()), degrees);
    }

    @Test
    public void drivesLikeAnyOther() {
        begin(false);
        assertArrayEquals("its own corrections are still in it", new byte[6], sensor.offset);
        assertEquals(0, sensor.linearScalar);
        assertEquals(0, sensor.angularScalar);
        Command go = robot.drive.follow(PATH);
        robot.run(go);
        double worst = 0;
        while (robot.scheduler().isRunning(go)) {
            loops(1);
            worst = Math.max(worst, Math.abs(robot.drive.velocity().speed() - hardware.sim.trueVelocity().speed()));
        }
        assertTrue("its speed is off by " + worst, worst < 6);
        isRight(0.8, 1);
        assertEquals("[]", robot.problems().toString());
        assertTrue("it asks for the status far too often", sensor.looks < 25);
    }

    /** A bad plug fails for a moment every now and then. That must not stop anything. */
    @Test
    public void aFailedReadIsNoPowerCut() {
        begin(false);
        Command go = robot.drive.follow(PATH);
        robot.run(go);
        for (int i = 0; robot.scheduler().isRunning(go); i++) {
            assertTrue("took too long", i < 500);
            sensor.deaf = i % 13 < 2;
            loops(1);
            assertFalse(robot.drive.isBlind());
        }
        sensor.deaf = false;
        loops(20);
        isRight(0.8, 1);
        assertNull(robot.odometryProblem());
    }

    /** It stops, lets the sensor calibrate again, and then drives the rest of the path. */
    @Test
    public void finishesThePathAfterAPowerCut() {
        for (int loops = 20; loops < 90; loops += 15) {
            begin(false);
            Command go = robot.drive.follow(PATH);
            robot.run(go);
            loops(loops);
            sensor.deaf = true;
            loops(5);
            sensor.deaf = false;
            hardware.restartOdometry();
            finish(go, 4);
            assertTrue(robot.problems().toString(), robot.problems().toString().contains("lost its power"));
            isRight(5, 1);
        }
    }

    /** With the encoders of the drive motors it need not stop for that. */
    @Test
    public void saysWhatIsWrongWithIt() {
        String[] words = {"cannot see the floor", "one of its two chips", "does not answer any more"};
        for (int i = 0; i < 3; i++) {
            begin(true);
            Command go = robot.drive.follow(PATH);
            robot.run(go);
            loops(30);
            if (i == 0) hardware.hideFloor(100);
            if (i == 1) sensor.broken = 0x40;
            if (i == 2) sensor.deaf = true;
            finish(go, 3);
            assertTrue(robot.drive.usesDriveWheels());
            assertTrue(robot.odometryProblem(), robot.odometryProblem().contains(words[i]));
            isRight(2, 1.5);
        }
    }
}
