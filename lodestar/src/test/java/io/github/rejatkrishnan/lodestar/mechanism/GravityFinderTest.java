package io.github.rejatkrishnan.lodestar.mechanism;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.Random;
import org.junit.Test;

/** Finding out how heavy a lift or an arm is, and how much friction it has, from the volts that it takes. */
public class GravityFinderTest {
    private static final double WEIGHT = 3, FRICTION = 0.9; // volts

    private final Random random = new Random(6);

    /** It moves for a while, and the volts are never quite right. */
    private void moves(GravityFinder pulls, double way, double seconds, double from, double to) {
        for (double t = 0; t < seconds; t += 0.01) {
            double shape = Math.cos(Math.toRadians(from + (to - from) * t / seconds));
            pulls.learn(WEIGHT * shape + way * FRICTION + 0.3 * random.nextGaussian(), shape, way, 0, 0.01);
        }
    }

    private static double sigma(double variance) {
        return Math.sqrt(variance);
    }

    /** On the way up it only learns what both of them take together. On the way down it learns which is which. */
    @Test
    public void tellsWeightFromFriction() {
        GravityFinder pulls = new GravityFinder(0, 2, 0.5, 0.6);
        moves(pulls, 1, 0.6, 0, 0);
        assertEquals(WEIGHT + FRICTION, pulls.gravity + pulls.friction, 0.3);
        assertTrue(sigma(pulls.unsureGravity) > 0.4 && sigma(pulls.unsureFriction) > 0.4);
        assertTrue("both together are well known", sigma(pulls.unsureGravity + 2 * pulls.both + pulls.unsureFriction) < 0.3);
        moves(pulls, -1, 0.6, 0, 0);
        assertEquals(WEIGHT, pulls.gravity, 0.3);
        assertEquals(FRICTION, pulls.friction, 0.3);
        assertTrue(sigma(pulls.unsureGravity) < 0.3 && sigma(pulls.unsureFriction) < 0.3);
    }

    /** An arm holds all of its weight when it points ahead, and nothing when it points up. So one way is enough for it. */
    @Test
    public void anArmLearnsBothOnOneWay() {
        GravityFinder pulls = new GravityFinder(0, 2, 0.5, 0.6);
        moves(pulls, 1, 1.5, -20, 100);
        assertEquals(WEIGHT, pulls.gravity, 0.4);
        assertEquals(FRICTION, pulls.friction, 0.4);
    }

    /** It picks something up. */
    @Test
    public void noticesWhenItGetsHeavier() {
        GravityFinder pulls = new GravityFinder(0.5, 0.2, FRICTION, 0.2);
        for (int i = 0; i < 6; i++) moves(pulls, i % 2 == 0 ? 1 : -1, 1, 0, 0);
        assertEquals(WEIGHT, pulls.gravity, 0.4);
        assertEquals(FRICTION, pulls.friction, 0.4);
    }

    /** When it speeds up, some of the volts may have gone into that, so it believes them less. */
    @Test
    public void believesLessWhileItSpeedsUp() {
        GravityFinder steady = new GravityFinder(0, 2, 0.5, 0.6), quick = new GravityFinder(0, 2, 0.5, 0.6);
        for (int i = 0; i < 10; i++) {
            steady.learn(4, 1, 1, 0, 0.01);
            quick.learn(4, 1, 1, 8, 0.01);
        }
        assertTrue(quick.gravity < 0.5 * steady.gravity);
        assertTrue(quick.unsureGravity > steady.unsureGravity);
        double before = steady.gravity;
        steady.learn(9, 1, 1, 0, 0); // no time has passed
        assertEquals(before, steady.gravity, 0);
    }
}
