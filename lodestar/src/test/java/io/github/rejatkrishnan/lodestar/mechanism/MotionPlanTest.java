package io.github.rejatkrishnan.lodestar.mechanism;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Random;
import org.junit.Test;

public class MotionPlanTest {
    private final Random random = new Random(1);
    private final MotionPlan plan = new MotionPlan();

    private double between(double low, double high) {
        return low + random.nextDouble() * (high - low);
    }

    /** Whatever it does at the moment, and however long each loop takes. */
    @Test
    public void stopsExactlyAtItsGoal() {
        for (int i = 0; i < 2000; i++) {
            double fastest = between(5, 400), hardest = fastest * between(2, 20), volts = between(6, 11);
            plan.limits(0, 100, fastest, hardest);
            double kV = volts / fastest / between(1.05, 2);
            plan.motor(volts, volts, kV, volts / hardest / between(1, 4));
            double goal = between(5, 95), from = between(5, 95), speed = between(-1, 1) * fastest;
            double needs = speed * speed / (2 * hardest), left = Math.abs(goal - from);
            double way = Math.signum(goal - from), past = Math.max(0, speed * way > 0 ? needs - left : 0);
            plan.begin(from, speed);
            plan.goTo(goal, 0);
            double rest = from + speed * Math.abs(speed) / (2 * hardest); // if it only slows down
            boolean fits = rest >= 0 && rest <= 100; // else its end has to stop it
            String which = "run " + i + " from " + from + " with " + speed + " to " + goal;
            for (int loop = 0; !plan.isAtRest(); loop++) {
                assertTrue(which + " takes too long", loop < 100000);
                double dt = between(0.002, 0.03), before = plan.speed;
                plan.advance(dt);
                assertTrue(which + " is too fast", Math.abs(plan.speed) <= fastest * 1.001);
                // It snaps to its goal within the last step of 2 ms.
                assertTrue(which + " is too hard", !fits || Math.abs(plan.speed - before) <= hardest * (dt + 0.007));
                assertTrue(which + " leaves its ends", plan.position > -0.02 && plan.position < 100.02);
                assertTrue(which + " goes past", (plan.position - goal) * way < past + 0.01 * fastest * 0.03 + 0.02);
            }
            assertEquals(which, goal, plan.position, 0);
        }
    }

    @Test
    public void takesNoLongerThanItHasTo() {
        plan.limits(0, 100, 50, 200);
        for (double way : new double[] {2, 10, 60}) {
            plan.begin(20, 0);
            plan.goTo(20 + way, 0);
            double seconds = 0;
            for (; !plan.isAtRest(); seconds += 0.01) plan.advance(0.01);
            double shortest = way < 12.5 ? 2 * Math.sqrt(way / 200) : way / 50 + 0.25;
            assertEquals(way + " in", shortest, seconds, 0.02);
        }
    }

    /** The faster a motor turns, the less is left to speed up. */
    @Test
    public void asksForNoMoreThanTheMotorHas() {
        double kV = 0.2, kA = 0.02;
        plan.limits(0, 100, 48, 400);
        plan.motor(10, 10, kV, kA);
        plan.begin(0, 0);
        plan.goTo(100, 0);
        for (int i = 0; i < 100; i++) {
            double before = plan.speed;
            plan.advance(0.01);
            double volts = kV * before + kA * (plan.speed - before) / 0.01;
            assertTrue("it needs " + volts, volts < 10.3 || plan.speed < before);
        }
    }

    @Test
    public void flyingPastIsNotArriving() {
        plan.limits(0, 100, 50, 200);
        plan.begin(20, 50);
        plan.goTo(21, 0);
        assertFalse(plan.arrives());
        plan.goTo(80, 0);
        assertTrue(plan.arrives());
        plan.go(10);
        assertFalse(plan.arrives());
    }

    @Test
    public void staysWhereItCanStopWhenTheDriverLetsGo() {
        plan.limits(0, 100, 50, 200);
        plan.begin(20, 0);
        for (int i = 0; i < 100; i++) {
            plan.go(30);
            plan.advance(0.01);
        }
        assertEquals(30, plan.speed, 1e-6);
        double rests = plan.position + 30 * 30 / 400.0, highest = 0;
        for (int i = 0; i < 100; i++) {
            plan.go(0);
            plan.advance(0.01);
            highest = Math.max(highest, plan.position);
        }
        assertEquals(rests, plan.position, 0.05);
        assertEquals(highest, plan.position, 1e-9);
        assertTrue(plan.isAtRest());
    }

    /** A driver lets go of the stick before the lift has ever moved, so nobody has told the plan yet how fast it may be. */
    @Test
    public void restsWhereItIsFromTheStart() {
        MotionPlan fresh = new MotionPlan();
        fresh.begin(20, 0);
        assertEquals(20, fresh.restingPlace(), 0);
    }

    /** It slows down in time also when the driver keeps pushing. */
    @Test
    public void staysBetweenItsEnds() {
        plan.limits(0, 100, 50, 200);
        plan.begin(50, 0);
        for (double push : new double[] {50, -50}) {
            for (int i = 0; i < 400; i++) {
                plan.go(push);
                plan.advance(0.01);
                assertTrue(plan.position > -0.01 && plan.position < 100.01);
            }
            assertEquals(push > 0 ? 100 : 0, plan.position, 0.01);
        }
    }

    @Test
    public void waitsForAMechanismThatIsStuck() {
        plan.limits(0, 100, 50, 200);
        plan.begin(20, 0);
        plan.goTo(80, 0);
        for (int i = 0; i < 200; i++) {
            plan.waitFor(20, 0, 3);
            plan.advance(0.01);
            assertTrue(plan.position < 24);
        }
    }
}
