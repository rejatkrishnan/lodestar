package io.github.rejatkrishnan.lodestar.mechanism;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.Random;
import org.junit.Test;

/** Lifts that fall, and turrets that roll on, while nobody counts how far. */
public class UnseenWayTest {
    private static final double TICK = 0.02;

    /** A mechanism that moves 25 inches in a second at most. */
    private static MotorModel moving(double from, double speed) {
        MotorModel m = new MotorModel();
        m.kS = 0.6;
        m.kV = 0.48;
        m.kA = 0.06;
        m.position = from;
        m.speed = speed;
        return m;
    }

    /** The way of something that takes so many volts to hold it, as far as anybody knows. Something without weight surely has none. */
    private static UnseenWay way(MotorModel before, double hold) {
        return new UnseenWay(before, at -> hold == 0 ? 0 : 1, new GravityFinder(hold, 0.15, before.kS, 0.35 * before.kS), 0, 26);
    }

    /** Where it really gets to in this time, with more or less friction than anybody has measured. */
    private static MotorModel really(MotorModel from, double friction, double hold, double seconds) {
        MotorModel real = from.copy();
        real.kS *= friction;
        for (double t = 0; t < seconds; t += 0.001) {
            real.roll(hold, 0.001);
            double inside = Math.max(0, Math.min(26, real.position));
            if (inside != real.position) real.speed = 0;
            real.position = inside;
        }
        return real;
    }

    @Test
    public void knowsHowFarItHasFallenOrRolledOn() {
        Random random = new Random(2);
        int sure = 0, days = 400;
        double worst = 0;
        for (int day = 0; day < days; day++) {
            double hold = day % 2 == 0 ? 1.4 : 0, seconds = 0.05 + 0.5 * random.nextDouble();
            MotorModel before = moving(26 * random.nextDouble(), -20 + 40 * random.nextDouble());
            MotorModel real = really(before, 0.6 + 0.9 * random.nextDouble(), hold, seconds);
            UnseenWay way = way(before, hold);
            way.take(seconds, real.speed, TICK);
            double off = Math.abs(way.place - real.position);
            worst = Math.max(worst, off);
            if (off <= way.doubt) sure++;
            assertEquals("inside its ends", 13, way.place, 13 + 1e-9);
        }
        assertTrue("off by up to " + worst, worst < 1.5);
        assertTrue("says how far off it may be in " + sure + " of " + days, sure > 0.95 * days);
    }

    /** It lies at its lowest place, or it has come to rest long ago. */
    @Test
    public void isSureWhenNothingCanHaveMoved() {
        UnseenWay way = way(moving(0, 0), 1.4);
        way.take(3, 0, TICK);
        assertEquals(0, way.place, 0);
        assertEquals(TICK, way.doubt, 1e-9);
        way = way(moving(8, 0), 0);
        way.take(60, 0, TICK);
        assertEquals(8, way.place, 0);
        assertEquals(TICK, way.doubt, 1e-9);
    }

    /** The second motor of a lift sits on the other hub. It goes on with what it was told last, and then it brakes. */
    @Test
    public void aSecondMotorHoldsIt() {
        UnseenWay alone = way(moving(20, 0), 1.4);
        alone.take(0.5, -7, TICK);
        assertTrue("it falls: " + alone.place, alone.place < 18.5);
        UnseenWay held = way(moving(20, 0), 1.4);
        held.hasHelpers(0.5, 1.4, 0.05);
        held.take(0.5, -1.5, TICK);
        assertTrue("it sinks slowly: " + held.place, held.place > 19 && held.place < 19.8);
    }
}
