package io.github.rejatkrishnan.lodestar.control;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** A hit changes the robot's speed at once, and it stays that way. A wrong reading of a sensor only does the first. */
public class HitsTest {
    private static final double DT = 0.011;

    private final Hits hits = new Hits();
    private double lastX, lastY, lastW;

    /** Takes in one reading of a robot whose motors do nothing, and that doesn't know its speed any better than by this much. */
    private boolean feels(double x, double y, double w, double unsure) {
        double c = Math.cos(-w * DT), s = Math.sin(-w * DT);
        hits.listen(x - (lastX * c - lastY * s), y - (lastX * s + lastY * c), w - lastW, c, s, DT, unsure, unsure / 10);
        lastX = x;
        lastY = y;
        lastW = w;
        return hits.since() == 0;
    }

    private void begin(double x, double y, double w) {
        hits.reset();
        lastX = x;
        lastY = y;
        lastW = w;
        for (int i = 0; i < 5; i++) assertTrue("nothing has happened yet", !feels(x, y, w, 0));
    }

    private static final double[][] WAYS = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {0.6, 0.8}, {-0.8, 0.6}};

    @Test
    public void oneWrongReadingIsNoHit() {
        for (double turns : new double[] {0, 3}) {
            for (double[] way : WAYS) {
                for (double wrong : new double[] {15, 40}) {
                    begin(50, 0, turns);
                    boolean felt = feels(50 + wrong * way[0], wrong * way[1], turns, 0);
                    for (int i = 0; i < 6; i++) felt |= feels(50, 0, turns, 0);
                    assertTrue(wrong + " in/s to " + way[0] + ", " + way[1] + " at " + turns + " rad/s", !felt);
                }
            }
            begin(50, 0, turns);
            boolean felt = feels(50, 0, turns + 1.5, 0);
            for (int i = 0; i < 6; i++) felt |= feels(50, 0, turns, 0);
            assertTrue("1.5 rad/s at " + turns, !felt);
        }
    }

    @Test
    public void aHitIsFeltRightAwayAndOnce() {
        for (double turns : new double[] {0, 3}) {
            for (double[] way : WAYS) {
                begin(50, 0, turns);
                double c = 50, x = c + 20 * way[0], y = 20 * way[1];
                int count = 0, first = -1;
                for (int i = 0; i < 8; i++) {
                    // From then on it goes on in that direction on the field, and the robot turns meanwhile.
                    double a = -turns * i * DT, vx = x * Math.cos(a) - y * Math.sin(a), vy = x * Math.sin(a) + y * Math.cos(a);
                    if (!feels(vx, vy, turns, 0)) continue;
                    if (first < 0) first = i;
                    count++;
                }
                String what = way[0] + ", " + way[1] + " at " + turns + " rad/s";
                assertEquals(what, 1, count);
                assertEquals(what + ": the next reading has to agree", 1, first);
                assertEquals(what, 6 * DT, hits.since(), 1e-9);
            }
        }
    }

    @Test
    public void aHitThatTurnsTheRobotCountsToo() {
        begin(0, 0, 0);
        assertTrue(!feels(0, 0, 1.5, 0));
        assertTrue(feels(0, 0, 1.5, 0));
    }

    /** The odometry may be read in the middle of the hit. */
    @Test
    public void aHitMayShowInTwoReadings() {
        begin(50, 0, 0);
        boolean felt = feels(38, 0, 0, 0);
        felt |= feels(26, 0, 0, 0);
        felt |= feels(26, 0, 0, 0);
        assertTrue(felt);
    }

    /** A robot with three odometry wheels doesn't know its speed that well when it is fast. So less than that says nothing. */
    @Test
    public void whatItDoesNotKnowIsNoHit() {
        begin(50, 0, 0);
        boolean felt = false;
        for (int i = 0; i < 8; i++) felt |= feels(30, 0, 0, 15);
        assertTrue(!felt);
        begin(50, 0, 0);
        for (int i = 0; i < 8; i++) felt |= feels(20, 0, 0, 15);
        assertTrue(felt);
    }
}
