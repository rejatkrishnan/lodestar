package io.github.rejatkrishnan.lodestar.control;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class CommandsTest {
    private static final double OFF = Double.NaN;
    private final Commands commands = new Commands();

    private double[] at(double time) {
        return commands.powers(commands.active(time, 0));
    }

    private void isTold(double... times) {
        for (double time : times) commands.add(time, new double[] {time, time, time, time}, 12 + time);
    }

    /** The robot only finds out afterwards that a motor was off. The others did what they were told all the time. */
    @Test
    public void aMotorMayHaveBeenOffForAWhile() {
        isTold(0.1, 0.2, 0.3);
        commands.wasOff(2, 0.15);
        assertEquals(4, commands.count());
        assertArrayEquals("before that", new double[] {0.1, 0.1, 0.1, 0.1}, at(0.14), 0);
        assertArrayEquals("in the middle of a command", new double[] {0.1, 0.1, OFF, 0.1}, at(0.16), 0);
        assertArrayEquals(new double[] {0.2, 0.2, OFF, 0.2}, at(0.25), 0);
        assertArrayEquals(new double[] {0.3, 0.3, OFF, 0.3}, at(9), 0);
        assertEquals("the battery is the same", 12.2, commands.volts(commands.active(0.25, 0)), 1e-9);
        assertFalse(commands.isLast(new double[] {0.3, 0.3, 0.3, 0.3}));
        isTold(0.4);
        assertArrayEquals("it does what it is told again", new double[] {0.4, 0.4, 0.4, 0.4}, at(9), 0);
    }

    @Test
    public void twoMotorsMayHaveBeenOff() {
        isTold(0.1, 0.2);
        commands.wasOff(0, 0.15);
        commands.wasOff(1, 0.15);
        assertArrayEquals(new double[] {OFF, OFF, 0.1, 0.1}, at(0.16), 0);
        assertArrayEquals(new double[] {OFF, OFF, 0.2, 0.2}, at(0.2), 0);
        assertArrayEquals(new double[] {0.1, 0.1, 0.1, 0.1}, at(0.1), 0);
    }

    /** Only the last ones are kept. */
    @Test
    public void itMayHaveBeenOffForVeryLong() {
        for (int i = 1; i <= 500; i++) isTold(i * 0.01);
        int before = commands.count();
        commands.wasOff(3, 0);
        assertEquals(before + 1, commands.count());
        for (double time = 4; time < 5; time += 0.01) {
            assertTrue(time + "", Double.isNaN(at(time)[3]));
            assertEquals(time, at(time)[0], 0.011);
        }
        commands.forget();
        commands.wasOff(3, 0.5);
        assertArrayEquals("it was never told anything", new double[] {0, 0, 0, OFF}, at(1), 0);
    }
}
