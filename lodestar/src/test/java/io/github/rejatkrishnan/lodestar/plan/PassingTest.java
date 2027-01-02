package io.github.rejatkrishnan.lodestar.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.path.Path;
import java.util.Collections;
import org.junit.Test;

/** How fast a robot may go on where it passes something. It drives to the right, 3 inches below a thing. */
public class PassingTest {
    private static final double LENGTH = 16, WIDTH = 14, BRAKES = 100, FREE = Double.MAX_VALUE;
    private static final Obstacle THING = Obstacle.box("thing", 30, 10, 50, 30);

    private final Path way = Path.from(0, 0, 0).lineTo(90, 0).keepHeading().build();

    /** So many inches along its way, and pushed so many inches off it toward the thing. */
    private double fastest(Path way, double from, double off) {
        Pose at = way.poseAt(from / way.length());
        Pose here = new Pose(at.x, at.y + off, at.heading);
        return new Passing(LENGTH, WIDTH, 70.67, Collections.singletonList(THING)).fastest(way, from, here, BRAKES);
    }

    @Test
    public void goesOnWithEnoughRoom() {
        for (double from = 0; from <= 90; from++) {
            for (double off : new double[] {0, 1.9, -5}) assertEquals(from + " in", FREE, fastest(way, from, off), 0);
        }
    }

    /** Somebody has pushed it so far off its way that it would pass the thing half an inch away. */
    @Test
    public void slowsDownInFrontOfIt() {
        assertEquals("the thing is still far away", FREE, fastest(way, 0, 2.5), 0);
        double before = FREE;
        for (double from = 9; from <= 21; from += 3) {
            double now = fastest(way, from, 2.5);
            assertTrue(from + " in: " + now + " after " + before, now < before);
            before = now;
        }
        assertEquals("right in front of it", 17, before, 3);
        assertTrue("it can brake harder", new Passing(LENGTH, WIDTH, 70.67, Collections.singletonList(THING)).fastest(way, 12, Pose.of(12, 2.5, 0), 200)
                > fastest(way, 12, 2.5) + 10);
    }

    @Test
    public void theLessRoomTheSlower() {
        double before = FREE;
        for (double off : new double[] {2.2, 2.5, 2.8, 3, 3.5}) {
            double now = fastest(way, 21, off);
            assertTrue(off + " in: " + now + " after " + before, off > 3 ? now == before : now < before);
            before = now;
        }
        assertEquals("it never stops there", 4, before, 1);
    }

    /** Whoever leans against the robot can't hold it there. */
    @Test
    public void goesOnBesideIt() {
        for (double from = 24; from <= 90; from += 2) assertEquals(from + " in", FREE, fastest(way, from, 2.8), 0);
    }

    /** One of its corners comes closer to the thing while it turns. */
    @Test
    public void mindsThatItTurns() {
        Path turns = Path.from(30, 0, 0).lineTo(50, 0).turnTo(40).build();
        assertEquals(FREE, fastest(turns, 0, -6), 0);
        assertTrue(fastest(turns, 0, 1.5) < 40);
        assertTrue(fastest(turns, 0, 1.5) > fastest(turns, 0, 2));
    }

    /** It drives along them all the time. */
    @Test
    public void doesNotMindTheWalls() {
        Path along = Path.from(-50, 63.5, 0).lineTo(20, 63.5).keepHeading().build(); // 0.2 in away
        for (double from = 0; from <= 60; from += 5) assertEquals(from + " in", FREE, fastest(along, from, 0), 0);
    }
}
