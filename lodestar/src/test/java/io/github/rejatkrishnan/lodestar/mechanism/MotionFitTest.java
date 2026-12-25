package io.github.rejatkrishnan.lodestar.mechanism;

import static org.junit.Assert.assertEquals;

import java.util.Random;
import org.junit.Test;

public class MotionFitTest {
    private final Random random = new Random(1);
    private final MotionFit goal = new MotionFit(0.05);

    @Test
    public void knowsHowFastItMoves() {
        double t = 0;
        goal.begin(3, t);
        for (int i = 0; i < 60; i++) {
            t += 0.004 + random.nextDouble() * 0.015;
            goal.isAt(3 + 80 * t, t, 5);
        }
        assertEquals(80, goal.speed, 0.5);
    }

    /** Also while it moves faster and faster. */
    @Test
    public void keepsUpWithIt() {
        double t = 0;
        goal.begin(0, t);
        for (int i = 0; i < 100; i++) {
            t += 0.004 + random.nextDouble() * 0.015;
            goal.isAt(100 * t * t, t, 5);
        }
        assertEquals(200 * t, goal.speed, 2);
    }

    @Test
    public void anotherGoalIsNoMovement() {
        double t = 0;
        goal.begin(10, t);
        for (int i = 0; i < 50; i++) {
            t += 0.01;
            goal.isAt(i < 25 ? 10 : -40, t, 5);
            assertEquals(0, goal.speed, 1e-9);
        }
    }

    @Test
    public void staysCalmWhenItsPlaceIsNotExact() {
        double t = 0, worst = 0;
        goal.begin(0, t);
        for (int i = 0; i < 500; i++) {
            t += 0.01;
            goal.isAt(0.05 * random.nextGaussian(), t, 5);
            worst = Math.max(worst, Math.abs(goal.speed));
        }
        assertEquals("degrees per second", 0, worst, 5);
    }
}
