package io.github.rejatkrishnan.lodestar.ftc;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple;
import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.PodCalibration;
import io.github.rejatkrishnan.lodestar.localization.SafeOdometry;
import java.lang.reflect.Proxy;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import org.junit.Test;

/** Runs the SDK's own Pinpoint driver on a make-believe Pinpoint, because only that shows what a failed read looks like. */
public class PinpointTest {
    private static final int VERSION = 2, CONTROL = 4, BULK = 18;
    private static final int READY = 1, CALIBRATING = 2;

    /** What the sensor would send: millimeters and radians. */
    private float x, y, heading, speedX;
    private int forwardTicks, version = 3, status = READY, command;
    private boolean unplugged;
    private int reads;

    private byte[] read(int register, int count) {
        ByteBuffer b = ByteBuffer.allocate(Math.max(40, count)).order(ByteOrder.LITTLE_ENDIAN);
        // The SDK hands over zeros when a read fails. So does this.
        if (!unplugged && register == VERSION) b.putInt(version);
        if (register == BULK) reads++;
        if (!unplugged && register == BULK) {
            b.putInt(status).putInt(700).putInt(forwardTicks).putInt(0);
            b.putFloat(x).putFloat(y).putFloat(heading).putFloat(speedX).putFloat(0).putFloat(0);
        }
        byte[] out = new byte[count];
        System.arraycopy(b.array(), 0, out, 0, count);
        return out;
    }

    private PinpointOdometry connect() {
        I2cDeviceSynchSimple device = (I2cDeviceSynchSimple) Proxy.newProxyInstance(getClass().getClassLoader(),
                new Class<?>[] {I2cDeviceSynchSimple.class}, (proxy, method, arguments) -> {
                    if (method.getName().equals("read")) return read((int) arguments[0], (int) arguments[1]);
                    if (method.getName().equals("write") && arguments[0].equals(CONTROL)) {
                        command = ByteBuffer.wrap((byte[]) arguments[1]).order(ByteOrder.LITTLE_ENDIAN).getInt();
                    }
                    Class<?> type = method.getReturnType();
                    return type == boolean.class ? (Object) false : type == int.class ? (Object) 0 : null;
                });
        return new PinpointOdometry(
                new GoBildaPinpointDriver(device, true), OdometryPod.GOBILDA_4_BAR, PodCalibration.none(), Clock.SYSTEM);
    }

    private void failsWithoutMovingTheRobot() {
        PinpointOdometry odometry = connect();
        x = 1000;
        y = -500;
        heading = 2;
        speedX = 300;
        forwardTicks = 5000;
        odometry.update();
        assertFalse(odometry.readFailed());
        double inches = odometry.pose().x, rolled = odometry.raw().forward;
        assertEquals(1000 / 25.4, inches, 1e-3);

        unplugged = true;
        odometry.update();
        assertTrue("the failed read went unnoticed", odometry.readFailed());
        assertEquals(inches, odometry.pose().x, 0);
        assertEquals(2, odometry.pose().heading, 1e-6);
        assertEquals("Auto Tune would see a jump", rolled, odometry.raw().forward, 0);

        unplugged = false;
        x = 1010;
        odometry.update();
        assertFalse(odometry.readFailed());
        assertEquals(1010 / 25.4, odometry.pose().x, 1e-3);
    }

    @Test
    public void failedReadDoesNotMoveTheRobot() {
        failsWithoutMovingTheRobot();
    }

    @Test
    public void failedReadOfAnOlderPinpointDoesNotMoveTheRobot() {
        version = 2;
        failsWithoutMovingTheRobot();
    }

    /** The robot stays where it is meanwhile, even if the sensor should count from zero again afterward. */
    @Test
    public void calibratingTheGyroDoesNotMoveTheRobot() throws InterruptedException {
        x = 508;
        heading = (float) Math.PI / 2;
        PinpointOdometry pinpoint = connect();
        SafeOdometry odometry = new SafeOdometry(pinpoint, Clock.SYSTEM);
        command = 0;
        odometry.calibrateGyro();
        status = CALIBRATING;
        assertEquals("this command would forget the position", 1, command);
        double began = Clock.SYSTEM.seconds();
        while (Clock.SYSTEM.seconds() < began + 0.35) {
            odometry.update();
            assertTrue("done too early", odometry.isCalibrating());
            Thread.sleep(10);
        }
        status = READY;
        x = y = heading = 0;
        odometry.update();
        assertFalse(odometry.isCalibrating());
        assertEquals(20, odometry.pose().x, 1e-3);
        assertEquals(Math.PI / 2, odometry.pose().heading, 1e-6);

        x = 25.4f; // an inch forward, and the robot still faces left
        odometry.update();
        assertEquals(20, odometry.pose().x, 1e-3);
        assertEquals(1, odometry.pose().y, 1e-3);
    }

    /** If it never says that it is done, the robot must not stand there for the whole match. */
    @Test
    public void doesNotWaitForeverForTheGyro() throws InterruptedException {
        PinpointOdometry pinpoint = connect();
        pinpoint.calibrateGyro();
        status = CALIBRATING;
        pinpoint.update();
        assertTrue(pinpoint.isCalibrating());
        Thread.sleep(1010);
        pinpoint.update();
        assertFalse(pinpoint.isCalibrating());
    }

    /** The robot can still play the match, so the program must start. */
    @Test
    public void saysWhenThePinpointDoesNotAnswer() {
        unplugged = true;
        PinpointOdometry odometry = connect();
        assertTrue(odometry.readFailed());
        assertTrue(odometry.problem(), odometry.problem().contains("does not answer"));
    }

    /** Waiting for an answer takes time. A robot that goes by its drive wheels has none to lose. */
    @Test
    public void asksASilentPinpointOnlyNowAndThen() throws InterruptedException {
        PinpointOdometry odometry = connect();
        unplugged = true;
        double began = Clock.SYSTEM.seconds(), silentSince = Double.NaN; // it noticed that no later than then
        double before, after = began, askedAt = began, saidNothingAt = began;
        int quiet = 0;
        while (after < began + 1.5) {
            reads = 0;
            before = Clock.SYSTEM.seconds();
            odometry.update();
            after = Clock.SYSTEM.seconds();
            assertTrue(odometry.readFailed());
            if (Double.isNaN(silentSince)) silentSince = after;
            // For half a second it asks on every loop, and after that every 0.1 s.
            if (reads == 0) {
                assertFalse("it does not ask any more", after < began + 0.5 || before > saidNothingAt + 0.1);
                quiet++;
            } else {
                assertFalse("it asks too often", askedAt > silentSince + 0.5 && after < askedAt + 0.1);
                askedAt = before;
                saidNothingAt = after;
            }
            Thread.sleep(5);
        }
        assertTrue("it asks all the time", quiet > 0);
        unplugged = false;
        x = 254;
        Thread.sleep(110);
        odometry.update();
        assertFalse(odometry.readFailed());
        assertEquals(10, odometry.pose().x, 1e-3);
    }
}
