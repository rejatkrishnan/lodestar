package io.github.rejatkrishnan.lodestar.mechanism;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** Pushes to and fro, as a mechanism does whose top speed is a wrong guess. */
public class ShakeWatchTest {
    private final ShakeWatch watch = new ShakeWatch();

    /** @return the seconds until it says that this shakes, or NaN if it never does */
    private double shakes(double power, double every) {
        watch.begin();
        for (int loop = 0; loop < 300; loop++) {
            double time = 0.01 * loop, way = (long) (time / every) % 2 == 0 ? 1 : -1;
            if (watch.shakes(power * way, time)) return time;
        }
        return Double.NaN;
    }

    @Test
    public void noticesHardPushesToAndFro() {
        assertEquals(0.36, shakes(1, 0.0601), 0.02);
        assertEquals(0.96, shakes(0.7, 0.1601), 0.02);
    }

    /** A long move pushes one way and then the other, and many short ones do that often, but not so quickly. */
    @Test
    public void movesAreNoShaking() {
        assertTrue(Double.isNaN(shakes(1, 0.3)));
        assertTrue("it corrects gently", Double.isNaN(shakes(0.5, 0.06)));
    }

    @Test
    public void beginsAnewWithEachGoal() {
        for (int i = 0; i < 50; i++) {
            if (i % 5 == 0) watch.begin();
            assertFalse(watch.shakes(i % 2 == 0 ? 1 : -1, 0.02 * i));
        }
    }
}
