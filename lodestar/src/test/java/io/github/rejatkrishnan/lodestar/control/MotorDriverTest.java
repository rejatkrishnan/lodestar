package io.github.rejatkrishnan.lodestar.control;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** A REV hub can brake a motor fully or let it coast, and nothing in between. */
public class MotorDriverTest {
    private static final double VOLTS = 12, BACK = 8; // what the motor makes by itself

    /** Pushes for a while, as a robot does before it has to stop. */
    private static MotorDriver pushes() {
        return pushes(new MotorDriver());
    }

    private static MotorDriver pushes(MotorDriver driver) {
        for (int i = 0; i < 20; i++) assertEquals(10 / VOLTS, driver.power(10, BACK, VOLTS), 1e-9);
        return driver;
    }

    /** One of the four for the drive wheels. */
    private static MotorDriver wheel() {
        return pushes(MotorDriver.forWheels()[2]);
    }

    @Test
    public void brakesRightOnAverage() {
        for (double wanted : new double[] {7.5, 6, 4, 2, 0.5}) {
            for (MotorDriver driver : new MotorDriver[] {pushes(), wheel()}) {
                int brakes = 0;
                for (int i = 0; i < 1000; i++) {
                    double power = driver.power(wanted, BACK, VOLTS);
                    if (power == 0) brakes++;
                    else assertTrue("that pushes the motor", power > 0 && power * VOLTS < BACK);
                }
                assertEquals(1 - wanted / BACK, brakes / 1000.0, 0.01);
            }
        }
    }

    /** A robot that lets its motors coast first goes too far before it brakes. */
    @Test
    public void beginsWithABrake() {
        for (double wanted : new double[] {7, 6, 4, 2, 0.5}) {
            assertEquals("asked for " + wanted + " V", 0, pushes().power(wanted, BACK, VOLTS), 0);
        }
    }

    /** A robot at full speed corrects something tiny in every loop. One brake would be far too much for that. */
    @Test
    public void wheelsDoNotBrakeForEveryLittleThing() {
        for (double wanted : new double[] {5.5, 4, 2, 0.5}) {
            assertEquals("that is no little thing: " + wanted + " V", 0, wheel().power(wanted, BACK, VOLTS), 0);
        }
        MotorDriver driver = wheel();
        for (int i = 0; i < 1000; i++) {
            assertTrue("it brakes for one loop with 6.5 V", driver.power(6.5, BACK, VOLTS) > 0);
            for (int k = 0; k < 3; k++) driver.power(10, BACK, VOLTS);
        }
        assertTrue(driver.power(6.5, BACK, VOLTS) > 0);
        assertEquals("when it lasts, it is worth a brake", 0, driver.power(6.5, BACK, VOLTS), 0);
    }

    /** With power the other way, a motor brakes harder than by itself. */
    @Test
    public void brakesHarderWithPowerTheOtherWay() {
        assertEquals(-3 / VOLTS, pushes().power(-3, BACK, VOLTS), 1e-9);
        assertEquals(-3 / VOLTS, MotorDriver.push(-3 / VOLTS, VOLTS, 0) / VOLTS, 1e-9);
        assertEquals(-11, MotorDriver.push(-3 / VOLTS, VOLTS, BACK), 1e-9);
        assertEquals("it coasts", 0, MotorDriver.push(3 / VOLTS, VOLTS, BACK), 1e-9);
        assertEquals(2, MotorDriver.push(10 / VOLTS, VOLTS, BACK), 1e-9);
    }
}
