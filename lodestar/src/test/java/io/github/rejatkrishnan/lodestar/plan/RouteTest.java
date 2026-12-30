package io.github.rejatkrishnan.lodestar.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.path.Path;
import org.junit.Test;

/** A way that is put together from straight pieces. */
public class RouteTest {
    private static double degrees(double radians) {
        return Math.toDegrees(Angles.wrap(radians));
    }

    /** All headings of a route say where the intake looks. Those of its path are for the robot. */
    @Test
    public void turnsOnItsWay() {
        Route route = new Route(0, 0, 0, Math.toRadians(90)); // the intake is on the left side
        route.goesTo(30, 0, Math.toRadians(40), 100);
        route.mark(7, 10);
        Path way = route.path();
        assertEquals(30, way.length(), 0.01);
        assertEquals(-90, degrees(way.start().heading), 0.5);
        assertEquals(-70, degrees(way.poseAt(0.5).heading), 0.5);
        assertEquals(-50, degrees(way.end().heading), 0.5);
        assertEquals("10 inches before its end", 20, route.marks().get(0)[0], 1);
        assertEquals(7, route.marks().get(0)[1], 0);
    }

    @Test
    public void turnsTheShorterWayAround() {
        Route route = new Route(0, 0, Math.toRadians(170), 0);
        route.goesTo(30, 0, Math.toRadians(-170), 100);
        assertEquals(180, Math.abs(degrees(route.path().poseAt(0.5).heading)), 0.5);
    }

    @Test
    public void roundsItsCorners() {
        Route route = new Route(0, 0, 0, 0);
        route.goesTo(30, 0, 0, 100);
        route.goesTo(30, 30, 0, 100);
        route.mark(1, 10);
        Path way = route.path();
        assertEquals(1, way.legs().size());
        double corner = nearest(way, 30, 0), off = nearest(way, 30, 20);
        assertTrue("it cuts the corner by " + corner + " in", corner > 0.5 && corner < 3);
        assertEquals(0, off, 0.1);
        Vec2 marked = way.poseAt(route.marks().get(0)[0] / way.length()).position();
        assertEquals("the mark is still 10 inches before the end", 0, marked.distanceTo(new Vec2(30, 20)), 1);
    }

    /** Where it stops, there is nothing to round, and it can turn there. */
    @Test
    public void stopsWhereItHasTo() {
        Route route = new Route(0, 0, 0, 0);
        route.goesTo(30, 0, 0, 100);
        route.turnsTo(Math.toRadians(90));
        route.goesTo(30, 30, Math.toRadians(90), 100);
        route.mark(1, 10);
        Path way = route.path();
        assertEquals(2, way.legs().size());
        assertEquals(0, nearest(way, 30, 0), 0.06);
        assertEquals(0, degrees(way.legs().get(0).end().heading), 0.5);
        assertEquals(90, degrees(way.legs().get(1).start().heading), 0.5);
        assertEquals("inches along the whole path", 50, route.marks().get(0)[0], 1);
    }

    @Test
    public void takesBackWhatDoesNotFit() {
        Route route = new Route(0, 0, 0, 0);
        route.goesTo(30, 0, 0, 100);
        int places = route.size();
        route.goesTo(30, 30, 0, 100);
        assertTrue(route.fits(places, (s, x, y, c, n) -> 0));
        assertFalse("something is in the way there", route.fits(places, (s, x, y, c, n) -> Math.max(0, 5 - Math.hypot(x - 30, y - 15))));
        assertTrue("it only asks for what is new", route.fits(places, (s, x, y, c, n) -> Math.max(0, 5 - Math.hypot(x - 15, y))));
        route.backTo(places);
        assertEquals(30, route.length(), 1e-9);
        assertEquals(30, route.path().end().x, 0.1);
        assertEquals(0, route.path().end().y, 0.1);
    }

    private static double nearest(Path way, double x, double y) {
        double least = Double.MAX_VALUE;
        for (Vec2 p : way.points(600)) least = Math.min(least, Math.hypot(p.x - x, p.y - y));
        return least;
    }
}
