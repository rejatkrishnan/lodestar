package io.github.rejatkrishnan.lodestar.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.path.Path;
import java.util.Collections;
import java.util.List;
import org.junit.Test;

/** Somebody may have got to where no camera has looked for a while. So the robot goes slowly there, or stops and looks first. */
public class LookoutTest {
    private static final double WALL = 70.67, EVERY = 0.05, LENGTH = 17, WIDTH = 15;
    private static final Pose HERE = Pose.of(-40, 0, 0), ASIDE = Pose.of(-40, 0, 90);
    private static final Path AHEAD = Path.from(-40, 0, 0).lineTo(40, 0).build();

    /** A camera that looks to the front, and sees the floor between two distances, up to so many inches to the left and to the right. */
    private static final class Eyes implements RobotWatcher {
        double far = 100, wide = 100;

        @Override
        public boolean collect(List<RobotSighting> out, Field field) {
            return true;
        }

        @Override
        public boolean canSee(double ahead, double left) {
            return ahead > 12 && ahead < far && Math.abs(left) < wide && Math.abs(Math.atan2(left, ahead)) < 0.7;
        }
    }

    private final Traffic traffic = new Traffic(Collections.<Obstacle>emptyList(), WALL);
    private final Lookout lookout = new Lookout(LENGTH, WIDTH, traffic.floor());
    private final Eyes eyes = new Eyes();
    private double time, faces; // in degrees

    /** The robot stands there for so many seconds, and faces this way. Its camera sees nobody. */
    private void looks(double degrees, double seconds) {
        looks(Collections.<RobotWatcher>singletonList(eyes), degrees, seconds);
    }

    private void looks(List<RobotWatcher> cameras, double degrees, double seconds) {
        for (double until = time + seconds; time < until; time += EVERY) {
            faces += Math.max(-30, Math.min(30, degrees - faces));
            traffic.look(cameras, time, Pose.of(HERE.x, HERE.y, faces));
        }
    }

    /** How fast the robot may go so many inches along its way, for what it has to brake for from there on. */
    private double mayGo(double from) {
        double there = lookout.seen(AHEAD, from, HERE, time);
        return there == Double.MAX_VALUE ? 200 : Math.sqrt(Math.pow(lookout.slowly(), 2) + 2 * 120 * (there - from));
    }

    /** It has turned to something else for some seconds. Then it goes on without looking first, only slower. After a while, it looks again. */
    @Test
    public void goesSlowlyWhereItHasLookedSomeSecondsAgo() {
        traffic.robotIs(LENGTH, WIDTH, null);
        looks(0, 1);
        assertEquals("right after it has looked", 200, mayGo(0), 0);

        looks(90, 2.5);
        assertEquals("nobody has got there that quickly", 200, mayGo(0), 0);

        looks(90, 1);
        assertEquals(30, mayGo(0), 8);
        assertFalse("it stops to look", lookout.isBlind());
        assertEquals("it turns to look", 0, lookout.turnsToSee(ASIDE, turn -> true), 0);

        looks(90, 5);
        assertTrue("it goes at " + mayGo(0), mayGo(0) < 20);
        assertTrue("it doesn't stop to look", lookout.isBlind());
        assertEquals("degrees that it turns to look", -90, Math.toDegrees(lookout.turnsToSee(ASIDE, turn -> true)), 30);
    }

    /** That is only for what is right ahead. Whoever may stand beside its way by now is no reason to go slowly. */
    @Test
    public void goesPastFloorThatItSawSomeSecondsAgo() {
        traffic.robotIs(LENGTH, WIDTH, null);
        looks(0, 1);
        eyes.wide = 11;
        looks(0, 3.5);
        assertEquals(200, mayGo(0), 0);
        looks(0, 5);
        assertEquals("there is nobody right ahead", Double.MAX_VALUE, lookout.seenAhead(), 0);
        assertEquals("but it hasn't seen the side for too long now", 40, mayGo(0), 8);
    }

    /** Beyond the floor that it has seen some seconds ago, nobody has ever looked. The robot is slow enough by then. */
    @Test
    public void brakesForWhatComesAfterThat() {
        traffic.robotIs(LENGTH, WIDTH, null);
        eyes.far = 60;
        looks(0, 1);
        looks(90, 3.5);
        assertEquals(30, mayGo(0), 8);
        double end = 0;
        while (end < 60 && mayGo(end) > 12) end += 0.5;
        assertEquals("inches along its way", 60 - LENGTH / 2 - Traffic.RADIUS, end, 6);
        for (double from = 0; from < end; from += 0.5) {
            double most = Math.sqrt(12 * 12 + 2 * 130 * (end - from + 3)); // it knows that place only to a few inches
            assertTrue("it goes at " + mayGo(from) + " in/s, " + (end - from) + " in before that", mayGo(from) < Math.min(most, 31));
        }
    }

    /** Its camera sends no pictures any more, so it can't stop for anybody. */
    @Test
    public void isCarefulSoonerWithoutPictures() {
        traffic.robotIs(LENGTH, WIDTH, null);
        looks(0, 1);
        looks(Collections.<RobotWatcher>emptyList(), 90, 3.5);
        assertEquals(Lookout.SLOWLY, mayGo(0), 1);
        assertEquals("no use in turning", 0, lookout.turnsToSee(ASIDE, turn -> true), 0);
    }

    /** While it waits, it only looks after those who may be why there is no other way. */
    @Test
    public void checksWhetherThoseNearItsWayAreStillThere() {
        traffic.robotIs(LENGTH, WIDTH, null);
        Pose goal = Pose.of(40, 0, 0);
        looks(0, 1);
        traffic.bumped(0, 45);
        looks(0, 1);
        assertEquals("degrees", 0, Math.toDegrees(lookout.turnsToCheck(HERE, goal, traffic.others(), turn -> true)), 0);
        traffic.bumped(-30, 25);
        looks(0, 1);
        assertEquals("degrees", 68 - 40, Math.toDegrees(lookout.turnsToCheck(HERE, goal, traffic.others(), turn -> true)), 8);
    }

    /** It only goes back to look around if it has seen the floor there. */
    @Test
    public void knowsWhereItHasLooked() {
        traffic.robotIs(LENGTH, WIDTH, null);
        Pose beside = Pose.of(-40, 34, 90);
        looks(0, 1);
        assertFalse(lookout.knows(beside, HERE, time));
        looks(90, 1);
        assertTrue(lookout.knows(beside, HERE, time));
        looks(0, 5);
        assertTrue(lookout.knows(beside, HERE, time));
        looks(0, 5);
        assertFalse("that was long ago", lookout.knows(beside, HERE, time));
    }
}
