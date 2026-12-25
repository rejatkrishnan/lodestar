package io.github.rejatkrishnan.lodestar.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class SpareGyroTest {
    private double says = 0.3;
    private int asked;
    private final SpareGyro gyro = new SpareGyro(() -> {
        asked++;
        return says;
    });

    /** Asking takes 2 ms, so a robot whose odometry works should hardly ever do it. */
    @Test
    public void isHardlyEverAsked() {
        for (int i = 0; i < 1000; i++) gyro.follow(i * 0.01, 1.3, 0.8, 0);
        assertEquals("while the robot stands or drives straight", 10, asked);
        asked = 0;
        for (int i = 1000; i < 2000; i++) gyro.follow(i * 0.01, 1.3, 0.8, 2);
        assertTrue("while it turns: " + asked, asked >= 1 && asked <= 3);
    }

    @Test
    public void knowsWhichWayTheRobotFaces() {
        assertTrue("not yet", Double.isNaN(gyro.heading()));
        gyro.follow(0, 1.3, 0.8, 0);
        says += 0.5;
        assertEquals(1.8, gyro.heading(), 1e-9);
        assertEquals("as the odometry would say it", 1.3, gyro.odometrysHeading(says), 1e-9);
        gyro.set(-1);
        says += 0.1;
        assertEquals("somebody has said which way it faces", -0.9, gyro.heading(), 1e-9);
        assertEquals("which does not matter to the odometry", 1.4, gyro.odometrysHeading(says), 1e-9);
    }

    @Test
    public void saysSoWhenItDoesNotKnow() {
        gyro.follow(0, 1.3, 0.8, 0);
        says = Double.NaN;
        assertTrue(Double.isNaN(gyro.heading()));
        gyro.follow(5, 1.9, 1.4, 0);
        gyro.set(2);
        says = 0.4;
        assertEquals("what it knew before still holds", 1.4, gyro.heading(), 1e-9);
        SpareGyro none = new SpareGyro(null);
        none.follow(0, 1, 1, 0);
        none.set(1);
        assertTrue(Double.isNaN(none.heading()));
    }
}
