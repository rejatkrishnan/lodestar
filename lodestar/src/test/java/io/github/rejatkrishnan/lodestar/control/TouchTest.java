package io.github.rejatkrishnan.lodestar.control;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** A robot with plain wheels remembers the wall that it has touched with a corner, until it is away from there. */
public class TouchTest {
    private static final double DT = 0.01;

    /** The corner that touches the wall is so many inches in front of the axle, and so many to the side. */
    private static final double AHEAD = 13.5, ASIDE = 7.5;

    private final Touch touch = new Touch();
    private double x, y, heading;

    /** Slides along a wall for a while. Its corner can only go along that, whatever the robot does. */
    private void slidesAlong(double wall, int side, int way, double rolls, double slides, double seconds) {
        for (double t = 0; t < seconds; t += DT) {
            double lean = heading - wall;
            // The corner's speed away from the wall is 0, so the robot has to turn like that.
            double turns = -(rolls * Math.sin(lean) + slides * Math.cos(lean)) / (way * AHEAD * Math.cos(lean) - side * ASIDE * Math.sin(lean));
            touch.feels(side, way, AHEAD, x, y, heading, rolls, slides, turns, DT);
            x += (rolls * Math.cos(heading) - slides * Math.sin(heading)) * DT;
            y += (rolls * Math.sin(heading) + slides * Math.cos(heading)) * DT;
            heading += turns * DT;
        }
    }

    @Test
    public void learnsWhereTheWallLeads() {
        for (double wall : new double[] {0, 90, -150}) {
            for (int side : new int[] {1, -1}) {
                for (int way : new int[] {1, -1}) {
                    touch.forget();
                    assertEquals(0, touch.side());
                    double leads = Math.toRadians(wall);
                    x = y = 0;
                    heading = leads + side * way * Math.toRadians(15);
                    slidesAlong(leads, side, way, way * 30, 0, 0.25);
                    String what = "wall at " + wall + ", side " + side + ", way " + way;
                    assertEquals(what, side, touch.side());
                    // 2 degrees toward the wall it may turn, and no further.
                    assertEquals(what, 0, Math.toDegrees(touch.tooFar(leads + side * way * Math.toRadians(2), way)), 1.5);
                    assertEquals(what, 10, Math.toDegrees(touch.tooFar(leads + side * way * Math.toRadians(12), way)), 1.5);
                    assertTrue(what, touch.tooFar(leads - side * way * Math.toRadians(20), way) < 0);
                }
            }
        }
    }

    @Test
    public void knowsWhichPlacesAreAtTheWall() {
        heading = Math.toRadians(5);
        slidesAlong(0, 1, 1, 30, 0, 0.25);
        double wall = y + AHEAD * Math.sin(heading) + ASIDE * Math.cos(heading);
        assertTrue("beyond it", touch.isAt(x + 20, wall + 3));
        assertTrue("half a robot away is too close to turn there", touch.isAt(x + 20, wall - ASIDE));
        assertFalse(touch.isAt(x + 20, wall - ASIDE - 2));
        touch.forget();
        assertFalse(touch.isAt(x + 20, wall + 3));
    }

    /** As long as it doesn't feel the wall again, it tries a little more with each inch. */
    @Test
    public void triesMoreWithEachInch() {
        slidesAlong(0, 1, 1, 30, 0, 0.1);
        double before = touch.tooFar(Math.toRadians(20), 1);
        for (int i = 1; i <= 20; i++) touch.rolls(x + i, y, 0, 1);
        assertEquals(1, touch.side());
        assertEquals(6, Math.toDegrees(before - touch.tooFar(Math.toRadians(20), 1)), 0.01);
    }

    @Test
    public void forgetsTheWall() {
        slidesAlong(0, 1, 1, 30, 0, 0.1);
        for (int i = 1; i <= 47; i++) touch.rolls(x + i, y, 0, 1);
        assertEquals("the wall may still be there", 1, touch.side());
        for (int i = 48; i <= 50; i++) touch.rolls(x + i, y, 0, 1);
        assertEquals("it has not touched it for 4 feet", 0, touch.side());

        slidesAlong(0, 1, 1, 30, 0, 0.1);
        touch.rolls(x + 1, y - 2, 0, 1);
        assertEquals(1, touch.side());
        touch.rolls(x + 2, y - 4, 0, 1);
        assertEquals("it has driven away from there", 0, touch.side());

        slidesAlong(0, 1, 1, 30, 0, 0.1);
        touch.rolls(x + 1, y + 0.5, 0, 1);
        assertEquals(1, touch.side());
        touch.rolls(x + 2, y + 1.5, 0, 1);
        assertEquals("its corner is where the wall should be, so there is none", 0, touch.side());
    }

    /** It knows the wall only to a few degrees. So after a while it seems to be a little further away, or closer. */
    @Test
    public void isNotSureWhereTheWallLeads() {
        slidesAlong(0, 1, 1, 30, 0, 0.1);
        for (int i = 1; i <= 30; i++) touch.rolls(x + i, y - i * Math.tan(Math.toRadians(8)), 0, 1);
        assertEquals(1, touch.side());
    }
}
