package io.github.rejatkrishnan.lodestar.ftc;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.PodCalibration;
import java.lang.reflect.Proxy;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import org.junit.Test;

/** Runs the SDK's own Pinpoint driver on a make-believe Pinpoint, because only that shows what a failed read looks like. */
public class PinpointTest {
    private static final int VERSION = 2, BULK = 18;

    /** What the sensor would send: millimeters and radians. */
    private float x, y, heading, speedX;
    private int forwardTicks, version = 3;
    private boolean unplugged;

    private byte[] read(int register, int count) {
        ByteBuffer b = ByteBuffer.allocate(Math.max(40, count)).order(ByteOrder.LITTLE_ENDIAN);
        // The SDK hands over zeros when a read fails. So does this.
        if (!unplugged && register == VERSION) b.putInt(version);
        if (!unplugged && register == BULK) {
            b.putInt(1).putInt(700).putInt(forwardTicks).putInt(0);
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
                    Class<?> type = method.getReturnType();
                    return type == boolean.class ? (Object) false : type == int.class ? (Object) 0 : null;
                });
        return new PinpointOdometry(
                new GoBildaPinpointDriver(device, true), OdometryPod.GOBILDA_4_BAR, PodCalibration.none());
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

    @Test
    public void saysWhenThePinpointDoesNotAnswer() {
        unplugged = true;
        IllegalStateException e = assertThrows(IllegalStateException.class, this::connect);
        assertTrue(e.getMessage(), e.getMessage().contains("does not answer"));
    }
}
