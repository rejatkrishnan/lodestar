package io.github.rejatkrishnan.lodestar.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.Random;
import org.junit.Test;

/** Where something is and how fast it goes, worked out from pictures that are all a little wrong. */
public class GuessTest {
    /** Nothing drives a ball. So it comes to rest, no matter how much time is between two pictures. */
    @Test
    public void aBallComesToRest() {
        for (double dt : new double[] {0.01, 0.05, 0.3, 6}) {
            Guess ball = Guess.moves(20, 10, 100, 20);
            ball.starts(0, 0, 1);
            ball.vx = 30;
            ball.vy = 40;
            for (int i = 0; i < Math.round(6 / dt); i++) ball.goesOn(dt);
            assertEquals("50 in/s, and 20 in/s less each second", 62.5, Math.hypot(ball.x, ball.y), 1e-6);
            assertEquals("it goes on straight", 0.75, ball.x / ball.y, 1e-6);
            assertEquals(0, Math.hypot(ball.vx, ball.vy), 1e-9);
        }
    }

    @Test
    public void findsOutHowFastItIs() {
        for (int seed = 0; seed < 20; seed++) {
            Random random = new Random(seed);
            Guess it = Guess.moves(30, 20, 60, 0);
            double x = 10, y = 5;
            it.starts(x + random.nextGaussian(), y + random.nextGaussian(), 1);
            for (int i = 0; i < 60; i++) {
                x += 18 * 0.05;
                y -= 12 * 0.05;
                it.goesOn(0.05);
                it.isFurther(1, 0, x + random.nextGaussian() - it.x, 1);
                it.isFurther(0, 1, y + random.nextGaussian() - it.y, 1);
            }
            assertEquals("seed " + seed, 0, Math.hypot(it.x - x, it.y - y), 1.5);
            assertEquals("seed " + seed, 0, Math.hypot(it.vx - 18, it.vy + 12), 12);
        }
    }

    /** A picture that is far off must not make it think that a robot flies. */
    @Test
    public void nothingIsFasterThanItCanBe() {
        Guess robot = Guess.moves(30, 20, 60, 0);
        robot.starts(0, 0, 1);
        robot.goesOn(0.05);
        robot.isFurther(1, 0, 40, 1);
        assertTrue("" + robot.vx, robot.vx > 0 && robot.vx <= 60);
    }

    /** The surer it is, the less a single picture counts. And one that fits is likelier than one that doesn't. */
    @Test
    public void whatHasBeenSeenOftenIsSure() {
        Guess it = Guess.stands(0.5, 0);
        it.starts(0, 0, 2);
        it.isFurther(1, 0, 1, 2);
        double first = it.x;
        assertEquals(0.5, first, 0.01);
        for (int i = 0; i < 30; i++) it.isFurther(1, 0, first - it.x, 2);
        double fits = it.isFurther(1, 0, 0, 2), before = it.x, doesNot = it.isFurther(1, 0, 5, 2);
        assertTrue(it.x - before < 0.4);
        assertTrue(fits + " and " + doesNot, fits > doesNot + 2);
        assertEquals("it doesn't move", 0, Math.hypot(it.vx, it.vy), 0);
    }

    /** A camera that is tilted a little is off by the same in all pictures from one place. So a hundred of them don't make it exact. */
    @Test
    public void manyPicturesFromFarAwayAreWorthLessThanOneFromNearby() {
        double ux = 0.6, uy = 0.8;
        Guess it = Guess.stands(0, 0.5);
        it.starts(0, 0, 6);
        for (int i = 0; i < 100; i++) it.isFurther(ux, uy, 0, 6);
        assertEquals("half of what one picture may be off", 3, Math.sqrt(it.unsure(ux, uy)), 0.01);
        assertEquals("nobody has looked in the other direction", 6, Math.sqrt(it.unsure(-uy, ux)), 0.01);
        it.isFurther(ux, uy, 5, 0.8);
        assertEquals(5, it.from(0, 0, ux, uy), 0.5);
        assertEquals(0, it.from(0, 0, -uy, ux), 1e-9);
    }

    @Test
    public void aWorseLookDoesNotMoveIt() {
        Guess it = Guess.stands(0, 0.5);
        it.starts(0, 0, 0.8);
        for (int i = 0; i < 5; i++) it.isFurther(1, 0, 0, 0.8);
        it.goesOn(5);
        double fits = it.isFurther(1, 0, 0, 5), doesNot = it.isFurther(1, 0, 15, 5);
        assertEquals(0, it.x, 0);
        assertTrue("it isn't likely all the same", fits > doesNot + 4);
    }

    /**
     * The robot backs away from it, so each look is a little worse than the one before. They still count, or it would stay forever where the first
     * few pictures were wrong.
     */
    @Test
    public void aLookThatIsHardlyWorseCountsToo() {
        Guess it = Guess.stands(0, 0.8);
        it.starts(0, 0, 3.4);
        for (int i = 0; i < 5; i++) it.isFurther(1, 0, 0, 3.4);
        double sure = it.unsure(1, 0);
        for (int i = 1; i <= 12; i++) {
            it.isFurther(1, 0, 3 - it.x, 3.4 + 0.02 * i);
            assertTrue("nobody gets less sure by looking", it.unsure(1, 0) <= sure + 1e-9);
        }
        assertEquals(3, it.x, 0.1);
    }
}
