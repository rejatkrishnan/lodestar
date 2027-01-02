package io.github.rejatkrishnan.lodestar.control;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.PlainRobot;
import org.junit.Test;

/** Plain wheels slide to the side on ice, and when something pushes the robot. Only how far and to which side tells which it is. */
public class PushFinderTest {
    private static final double DT = 0.01;

    /** The omni wheels of this robot are in front, and so is its weight. */
    private final DriveModel model = PlainRobot.tunedOnce().model;
    private final PushFinder finder = new PushFinder(model);

    /**
     * Turns for so many seconds.
     *
     * @param rolls in/s ahead, and {@code turns} rad/s to the left
     * @param slides how many inches its axle slides to the left for each radian that it turns
     * @return where it felt a push to in the end
     */
    private double goes(double seconds, double rolls, double turns, double slides) {
        for (double t = 0; t < seconds; t += DT) {
            double speed = slides * Math.abs(turns);
            finder.slides(speed, 1e9, 1, DT);
            finder.turns(rolls, speed, speed * DT, turns, DT);
        }
        return finder.to();
    }

    @Test
    public void slidingOnIceIsNoPush() {
        assertTrue(model.swings + "", model.swings > 3);
        for (int way : new int[] {1, -1}) {
            goes(0.1, 0, 0, 0);
            // Without any grip, it turns around its weight. So its axle swings out the other way.
            assertEquals(0, goes(0.8, 0, 3 * way, -way * model.swings), 0);
            assertFalse(finder.isPushed());
        }
    }

    @Test
    public void aWallPushesItFurther() {
        for (int way : new int[] {1, -1}) {
            goes(0.1, 0, 0, 0);
            assertEquals(-way, goes(0.3, 0, 3 * way, -way * (model.swings + 4)), 0);
            assertTrue(finder.isPushed());
        }
    }

    @Test
    public void aWallPushesItToTheOtherSide() {
        for (int way : new int[] {1, -1}) {
            goes(0.1, 0, 0, 0);
            assertEquals(way, goes(0.3, 0, 3 * way, way * 2.5), 0);
            assertTrue(finder.isPushed());
        }
    }

    /** A bend throws the robot outward, and on ice nothing stops that. */
    @Test
    public void aBendMayThrowItOutward() {
        for (int way : new int[] {1, -1}) {
            goes(0.1, 40, 0, 0);
            double out = 0;
            for (double t = 0; t < 0.3; t += DT) {
                out += 40 * 2 * DT;
                double speed = -way * 0.9 * out;
                finder.slides(speed, 1e9, 1, DT);
                finder.turns(40, speed, speed * DT, 2 * way, DT);
                assertFalse(t + " s", finder.isPushed());
            }
            // To the inside of the bend, only something else can push it.
            goes(0.1, 40, 0, 0);
            assertEquals(way, goes(0.3, 40, 2 * way, way * 2.5), 0);
        }
    }

    /** After a hard shove, the robot slides on by itself for a while. */
    @Test
    public void aShoveIsNoWall() {
        goes(0.1, 30, 0, 0);
        double speed = 40, hit = 0;
        int thrown = 0;
        while (speed > 0) {
            finder.slides(speed, hit, 1, DT);
            finder.turns(30, speed, speed * DT, -1, DT);
            assertEquals("still " + speed + " in/s", 0, finder.to(), 0);
            if (finder.isThrown()) thrown++;
            speed -= 0.5 * model.maxAccelY * DT;
            hit += DT;
        }
        assertTrue("for " + thrown * DT + " s", thrown * DT > 0.1);
        assertFalse(finder.isThrown());
        // What pushes it from then on is something else. A bend to the right never throws it to the right.
        goes(0.1, 30, 0, 0);
        assertEquals(-1, goes(0.3, 30, -1, -2.5), 0);
    }

    /** One of its corners runs into something in the middle of a turn. What the robot knew about the floor until then is right. */
    @Test
    public void noticesWhenSomethingStopsATurn() {
        goes(0.1, 0, 0, 0);
        goes(0.3, 0, 4, 0);
        assertTrue(finder.sinceStopped() > 0.3);
        assertFalse(finder.begins());
        goes(0.5 * DT, 0, 1.5, 0);
        assertEquals(0, finder.sinceStopped(), 0);
        assertTrue(finder.begins());
        goes(0.1, 0, 1.5, 0);
        assertEquals(0.1, finder.sinceStopped(), 1.5 * DT);
        // Its motors can't stop a turn that quickly, but they can do this.
        for (double w = 4; w > 0; w -= 0.9 * model.maxAccelW * DT) goes(0.5 * DT, 0, w, 0);
        assertTrue(finder.sinceStopped() > 0.1);
    }
}
