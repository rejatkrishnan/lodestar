package io.github.rejatkrishnan.lodestar.ftc;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class HubReadTest {
    private double now = 100;
    private final HubRead hub = new HubRead(() -> now);

    /** One loop in which two motors are read. The hub only takes time for the first one. */
    private void loop(double took) {
        hub.beginLoop();
        double began = now;
        hub.read(() -> {
            now += took;
            return 5;
        });
        now += 0.004;
        assertEquals(7, hub.read(() -> 7));
        assertEquals(began + took / 2, hub.at(), 1e-9);
        now += 0.004;
    }

    @Test
    public void knowsWhenAReadingTookTooLong() {
        for (int i = 0; i < 20; i++) {
            loop(i % 2 == 0 ? 0.002 : 0.0025);
            assertTrue(hub.onTime());
        }
        loop(0.008);
        assertFalse(hub.onTime());
        loop(0.002);
        assertTrue(hub.onTime());
    }

    /** A hub that has become slow for good is no reason to ignore it for good. */
    @Test
    public void getsUsedToASlowHub() {
        for (int i = 0; i < 20; i++) loop(0.002);
        for (int i = 0; i < 60; i++) loop(0.006);
        assertTrue(hub.onTime());
    }
}
