package io.github.rejatkrishnan.lodestar.mechanism;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Random;
import org.junit.Test;

/** Lifts that move for the first time. Their encoder is the motor's own, or another one that counts faster. */
public class SpeedFinderTest {
    /** Ticks per second that the type of the motor says for its own encoder, and what that really does. */
    private static final double TYPE = 2737, OWN = 2800;

    /** Inches per second at full power. */
    private static final double FASTEST = 40;

    private final Random random = new Random(6);
    private final double[] sentAt = new double[1000], sentVolts = new double[1000];
    private int sent;
    private MotorModel lift;
    private SpeedFinder finder;
    private double time, tick, hold;
    private boolean blocked;

    /**
     * @param finer how many times faster the encoder counts than the motor's own
     * @param settles seconds that the lift needs to get going
     */
    private void build(double finer, double settles, double friction, double gravity) {
        lift = new MotorModel();
        lift.kV = 12 / FASTEST;
        lift.kA = settles * lift.kV;
        lift.kS = friction;
        lift.loss = 0.1;
        hold = gravity;
        tick = FASTEST / (OWN * finer);
        sent = 0;
        time = 0;
        blocked = false;
        finder = new SpeedFinder(12 / (TYPE * tick), true, false);
        finder.begin(0, 0, 0);
    }

    /** One loop. The volts reach the motor 20 ms later. */
    private void loop(double volts) {
        finder.sent(time, volts, hold);
        sentAt[sent] = time;
        sentVolts[sent++] = volts;
        double until = time + 0.001 * (5 + random.nextInt(10));
        for (; time < until; time += 0.0005) {
            double given = hold;
            for (int i = Math.max(0, sent - 10); i < sent; i++) if (sentAt[i] + 0.02 <= time) given = sentVolts[i];
            if (!blocked) lift.move(given, hold, 0.0005);
        }
        finder.isAt(Math.rint(lift.position / tick) * tick, time, tick);
    }

    /** @return the seconds until it knows something */
    private double push(double way, double room) {
        double began = time;
        while (finder.feels() && time - began < 1) {
            if (!finder.pushes() && finder.isCalm(time, tick)) finder.begins(way, room);
            loop(hold + (finder.pushes() ? finder.firstPush(time) : 0));
        }
        return time - began;
    }

    @Test
    public void tellsTheMotorsOwnEncoderFromAnother() {
        for (double finer : new double[] {0.9, 1, 1.1, 15, 50}) {
            for (double settles : new double[] {0.05, 0.12, 0.35}) {
                for (double friction : new double[] {0.3, 1.2}) {
                    for (int way = -1; way < 2; way += 2) {
                        build(finer, settles, friction, 2);
                        String about = finer + " times, " + settles + " s, " + friction + " V, way " + way;
                        assertEquals(about, 0.2, push(way, 6), 0.15);
                        assertTrue(about, finder.moves());
                        assertEquals(about, finer > 2, finder.isAnother());
                        assertEquals(about, 1, finder.speed() / lift.speed, 0.35);
                        assertEquals(about, 0, Math.log(finder.kV() / lift.kV), 2.6 * finder.doubt());
                        while (time < 0.65) loop(hold + 9 * way);
                        assertEquals(about, 0, Math.log(finder.kV() / lift.kV), finer > 2 ? 0.75 : 0.15);
                    }
                }
            }
        }
    }

    /** It has to stop within the first quarter of a short way, so it has to know enough by then. */
    @Test
    public void knowsSomethingInTime() {
        for (double finer : new double[] {1, 15}) {
            build(finer, 0.12, 0.5, 0);
            push(1, 0.3);
            assertEquals(finer + " times", 0.3, lift.position, 0.25);
        }
    }

    /** A lift that still sinks would only show how fast it sinks. But nobody waits for long. */
    @Test
    public void waitsUntilItIsCalm() {
        build(15, 0.12, 0.5, 0);
        lift.speed = 12;
        finder.begin(0, 0, 12);
        double calmAt = Double.NaN;
        while (time < 0.5 && Double.isNaN(calmAt)) {
            loop(0);
            if (finder.isCalm(time, tick)) calmAt = time;
        }
        assertEquals("it has stopped", 0, lift.speed, 0.5);
        assertEquals(0.3, calmAt, 0.05);
        build(15, 0.12, 0.5, 0);
        finder.begin(0, 0, 12);
        lift.speed = 12;
        while (!finder.isCalm(time, tick)) loop(12);
        assertEquals("something keeps it going", 0.41, time, 0.02);
    }

    @Test
    public void triesAgainWhenNothingMovesIt() {
        build(15, 0.12, 0.5, 2);
        blocked = true;
        assertEquals(0.2, push(1, 6), 0.05);
        assertTrue(finder.knowsNothing());
        assertFalse("it doesn't push all the time", finder.feels());
        finder.triesAgain();
        assertTrue(finder.feels());
        push(1, 6);
        assertTrue(finder.knowsNothing());
        blocked = false; // while it only leans on it
        for (int i = 0; i < 5; i++) loop(hold + 3);
        assertTrue("now it moves", finder.feels());
        for (int i = 0; i < 40; i++) loop(hold);
        push(1, 6);
        assertTrue(finder.isAnother());
        assertEquals(1, finder.kV() / lift.kV, 0.4);
    }

    /** An encoder without its cable says nothing. A motor's own should have counted by now. */
    @Test
    public void knowsHowFarItShouldHaveCounted() {
        build(1, 0.12, 0.5, 2);
        finder.isCalm(0, tick);
        for (int i = 0; i < 8; i++) loop(hold);
        blocked = true;
        finder.begins(1, 6);
        double began = time;
        while (time - began < 0.1) loop(hold + finder.firstPush(time));
        MotorModel free = lift.copy();
        free.move(hold + finder.firstPush(time) - 1, hold, time - began - 0.02);
        assertEquals("it might be heavier than most", 0.7 * free.position, finder.misses(), 0.5 * free.position);
        assertTrue(finder.shouldMake() > 0.5);
    }
}
