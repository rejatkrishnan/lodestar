package io.github.rejatkrishnan.lodestar.control;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class BounceFinderTest {
    private final BounceFinder finder = new BounceFinder();

    /** Moves so many inches in a hundredth of a second, while its wheels push ahead. */
    private boolean ahead(double inches) {
        return finder.listen(inches, 0, 100, 0, 1, 0, 0.01);
    }

    private void bounceOffAWall() {
        for (int i = 0; i < 20; i++) assertFalse(ahead(0.08));
        assertFalse(ahead(-0.01)); // that may just be noise
        assertTrue(ahead(-0.03));
    }

    @Test
    public void waitsUntilTheRobotGetsFartherThanBefore() {
        bounceOffAWall();
        assertTrue(ahead(0.02));
        assertTrue(ahead(0.02)); // at the wall again
        assertTrue(ahead(-0.01));
        assertTrue(ahead(0.02));
        assertFalse(ahead(0.03)); // whatever it was gave way
        assertFalse(ahead(0.08));
    }

    @Test
    public void knowsWhereTheWallIsAfterATurn() {
        bounceOffAWall();
        assertTrue(finder.listen(0, 0, 0, 100, 0, 1, 0.01)); // a quarter turn to the right: the wall is on its left
        assertFalse(finder.listen(0, 0, 0, -100, 1, 0, 0.01)); // away from it
    }

    @Test
    public void brakingIsNoBounce() {
        for (double speed = 40; speed > 4; speed -= 1.5) assertFalse(finder.listen(0.01 * speed, 0, -150, 0, 1, 0, 0.01));
        // Then the wheels push it back the way it came.
        for (int i = 0; i < 5; i++) finder.listen(-0.02 * i, 0, -150, 0, 1, 0, 0.01);
        assertFalse(finder.listen(-0.1, 0, -150, 0, 1, 0, 0.01));
    }
}
