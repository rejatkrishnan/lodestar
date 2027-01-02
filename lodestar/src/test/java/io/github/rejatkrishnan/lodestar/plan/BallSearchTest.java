package io.github.rejatkrishnan.lodestar.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.season.Game;
import java.util.Collections;
import java.util.List;
import org.junit.Test;

/** Where the robot looks for balls when it sees none. */
public class BallSearchTest {
    private static final double WALL = Game.FIELD_WALL;
    private static final Pose HERE = Pose.of(0, -45, 0);

    /** It looks to the front, and sees the floor from 15 inches to 60. */
    private static final BallSearch.Camera CAMERA = (ahead, left) -> ahead > 15 && ahead < 60 && Math.abs(left) < 0.45 * ahead;

    private final BallSearch search = new BallSearch(WALL);

    private List<Pose> next(double now, Pose here, Traffic.Where stands) {
        return search.next(now, here, Collections.singletonList(CAMERA), (x, y) -> true, stands, false).get();
    }

    private void looks(double time, Traffic.Where seen) {
        search.looks(time, HERE, seen, (x, y) -> false);
    }

    private List<Pose> next(double now) {
        return next(now, HERE, (x, y) -> Math.max(Math.abs(x), Math.abs(y)) < 58);
    }

    /** What share of the field a robot sees from there, that lies where somebody asks for. */
    private static double share(Pose from, Traffic.Where part) {
        int all = 0, in = 0;
        for (double x = -WALL; x < WALL; x += 4) {
            for (double y = -WALL; y < WALL; y += 4) {
                Pose at = new Pose(x, y, 0).relativeTo(from);
                if (!CAMERA.contains(at.x, at.y)) continue;
                all++;
                if (part.isIt(x, y)) in++;
            }
        }
        return in / (double) all;
    }

    /** To turn on the spot is the quickest. So it does that as long as it sees enough of the field from there. */
    @Test
    public void looksAroundFirst() {
        Pose first = next(0).get(0);
        assertEquals(0, first.distanceTo(HERE), 0);
        assertTrue("it looks at the wall: " + first, share(first, (x, y) -> true) > 0 && Math.sin(first.heading) > -0.3);
    }

    @Test
    public void looksWhereNobodyHasLooked() {
        looks(0, (x, y) -> x < 10);
        List<Pose> places = next(1);
        assertFalse(places.isEmpty());
        for (Pose p : places) assertTrue("it goes to " + p, share(p, (x, y) -> x > 10) > 0.6);
        looks(1, (x, y) -> y > 0);
        places = next(2);
        assertTrue("it goes to " + places.get(0), share(places.get(0), (x, y) -> x > 10 && y < 0) > 0.6);
    }

    /** Somebody may roll a ball there later. */
    @Test
    public void looksAgainAfterAWhile() {
        looks(0, (x, y) -> true);
        assertTrue(next(0.1).isEmpty());
        assertFalse(next(12).isEmpty());
    }

    /** The balls that it has pushed away lie somewhere around there. */
    @Test
    public void looksWhereItHasPushedABall() {
        looks(0, (x, y) -> true);
        search.forget(40, -40, 14);
        Pose best = next(0.1).get(0);
        assertTrue("it goes to " + best, share(best, (x, y) -> Math.hypot(x - 40, y + 40) < 16) > 0.2);
    }

    /** Another robot stands in front of it. What that hides can't be seen from here, no matter how long this one looks. */
    @Test
    public void doesNotStareAtWhatSomebodyHides() {
        Traffic.Where behind = (x, y) -> x > 20 && x < 60 && Math.abs(y + 45) < 16;
        looks(0, (x, y) -> !behind.isIt(x, y));
        Pose first = next(0.1).get(0);
        assertEquals("nothing is worth more than a look from right here", 0, first.distanceTo(HERE), 0);
        assertTrue("it looks to " + first, share(first, behind) > 0.5);

        search.looks(0.5, HERE, (x, y) -> !behind.isIt(x, y), behind);
        List<Pose> places = next(0.6);
        assertFalse(places.isEmpty());
        for (Pose p : places) {
            assertTrue("it goes to " + p, p.distanceTo(HERE) > 11);
            assertTrue("it looks from " + p, share(p, behind) > 0.15);
        }
        // After a while, the other one may have left.
        assertTrue(next(4.7).stream().anyMatch(p -> p.distanceTo(HERE) == 0 && share(p, behind) > 0.3));

        // From the first of these, it sees a part of that.
        search.looks(1.5, places.get(0), (x, y) -> !behind.isIt(x, y) || y < -45, (x, y) -> behind.isIt(x, y) && y >= -45);
        for (Pose p : next(1.6)) assertTrue("it looks from " + p, share(p, (x, y) -> behind.isIt(x, y) && y >= -45) > 0.1);
    }

    /** Beside something, it can't turn. */
    @Test
    public void onlyLooksFromWhereItCanStand() {
        Traffic.Where stands = (x, y) -> x < -20 && y > 20 && x > -58 && y < 58;
        List<Pose> places = next(0, HERE, stands);
        assertFalse(places.isEmpty());
        for (Pose p : places) assertTrue("it goes to " + p, stands.isIt(p.x, p.y));
        assertTrue(next(0, HERE, (x, y) -> false).isEmpty());
    }
}
