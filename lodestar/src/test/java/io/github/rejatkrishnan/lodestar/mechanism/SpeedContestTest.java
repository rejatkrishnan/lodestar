package io.github.rejatkrishnan.lodestar.mechanism;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Random;
import org.junit.Test;

/** Lifts that go up and down with an encoder that counts faster or slower than the type of their motor says. */
public class SpeedContestTest {
    /** Ticks per second that the type of the motor says for its own encoder, and what that really does. */
    private static final double TYPE = 2737, OWN = 2800;

    /** Inches per second at full power. */
    private static final double FASTEST = 40;

    private final Random random = new Random(3);
    private final double[] sentAt = new double[2000], sentVolts = new double[2000];
    private int sent;
    private MotorModel lift;
    private SpeedContest contest;
    private double time, tick, hold, rough;
    private double believed; // volts for one inch per second that the lift goes by
    private int changes; // how often that changed
    private boolean weighed, blocked, unplugged;

    /**
     * @param finer how many times faster the encoder counts than the motor's own
     * @param settles seconds that the lift needs to get going
     */
    private void build(double finer, double settles, double friction, boolean surelyAnother) {
        lift = new MotorModel();
        lift.kV = 12 / FASTEST;
        lift.kA = settles * lift.kV;
        lift.kS = friction;
        lift.loss = 0.1;
        hold = 2;
        tick = FASTEST / (OWN * finer);
        sent = changes = 0;
        time = rough = 0;
        blocked = unplugged = false;
        believed = surelyAnother ? 1.8 * lift.kV : 12 / (TYPE * tick);
        isWeighed(true, surelyAnother);
    }

    /** Whether somebody has written down how heavy it is. */
    private void isWeighed(boolean yes, boolean surelyAnother) {
        weighed = yes;
        contest = new SpeedContest(0, 0, believed, yes, 1.5, surelyAnother);
    }

    /** One loop. The volts reach the motor 20 ms later. */
    private void loop(double volts) {
        contest.sent(time, volts, weighed ? hold : 0);
        sentAt[sent] = time;
        sentVolts[sent++] = volts;
        double until = time + 0.001 * (5 + random.nextInt(10)), rubs = rough * random.nextGaussian();
        for (; time < until; time += 0.0005) {
            double given = hold;
            for (int i = Math.max(0, sent - 10); i < sent; i++) if (sentAt[i] + 0.02 <= time) given = sentVolts[i];
            if (!blocked) lift.move(given, hold + rubs, 0.0005);
        }
        contest.read(time, unplugged ? 0 : Math.rint(lift.position / tick) * tick, tick);
        if (contest.isSettled() || !contest.knowsBetter(believed)) return;
        believed = contest.kV();
        changes++;
    }

    private void loops(double volts, double seconds) {
        double until = time + seconds;
        while (time < until) loop(hold + volts);
    }

    /** A push, a brake, and a rest. */
    private void move(double volts, double seconds) {
        loops(volts, seconds);
        loops(-volts / 2, 0.08);
        loops(0, 0.25);
    }

    private void work() {
        for (int k = 0; k < 3; k++) {
            move(6, 0.3);
            move(-4, 0.2);
            move(9, 0.15);
            move(-6, 0.25);
        }
    }

    private String about(double finer, double settles, double friction) {
        return finer + " times, " + settles + " s, " + friction + " V: " + believed / lift.kV + " after " + changes;
    }

    @Test
    public void findsTheRealTopSpeed() {
        for (double finer : new double[] {0.25, 0.4, 2.5, 4, 15, 50}) {
            for (double settles : new double[] {0.06, 0.12, 0.25}) {
                for (double friction : new double[] {0.4, 1}) {
                    build(finer, settles, friction, false);
                    work();
                    assertEquals(about(finer, settles, friction), 0, Math.log(believed / lift.kV), 0.25);
                }
            }
        }
    }

    @Test
    public void leavesTheMotorsOwnEncoderAlone() {
        for (double finer : new double[] {0.92, 1, 1.08}) {
            for (double settles : new double[] {0.06, 0.12, 0.25}) {
                for (double friction : new double[] {0.4, 1}) {
                    build(finer, settles, friction, false);
                    work();
                    assertEquals(about(finer, settles, friction), 0, changes);
                    assertTrue(about(finer, settles, friction), contest.isSettled());
                }
            }
        }
    }

    /** Somebody wants it to go faster than it could with the motor's own encoder. */
    @Test
    public void knowsThatItIsAnotherEncoder() {
        for (double settles : new double[] {0.06, 0.12, 0.25}) {
            build(15, settles, 0.6, true);
            work();
            assertEquals(about(15, settles, 0.6), 0, Math.log(believed / lift.kV), 0.25);
        }
    }

    /** Something that is in its way, or a cable that is off, says nothing about its top speed. */
    @Test
    public void learnsNothingWhileItDoesNotCount() {
        for (double finer : new double[] {1, 15}) {
            for (int k = 0; k < 2; k++) {
                build(finer, 0.12, 0.6, false);
                if (k == 0) blocked = true;
                else unplugged = true;
                loops(8, 1);
                loops(-8, 1);
                assertEquals(0, changes);
                assertFalse(contest.isSettled());
                if (unplugged) contest.goesOn(time, Math.rint(lift.position / tick) * tick, lift.speed, tick);
                blocked = unplugged = false;
                work();
                assertEquals(about(finer, 0.12, 0.6), 0, Math.log(believed / lift.kV), 0.25);
                assertEquals(about(finer, 0.12, 0.6), finer > 1, changes > 0);
            }
        }
    }

    /** Robots bump into each other. */
    @Test
    public void isNotConfusedByABump() {
        for (double finer : new double[] {1, 15}) {
            for (double bump : new double[] {-0.6, -0.3, 0.5}) {
                build(finer, 0.12, 0.6, false);
                for (int k = 0; k < 6; k++) {
                    int way = k % 2 == 0 ? 1 : -1;
                    loops(7 * way, 0.15);
                    lift.speed += bump * lift.speed;
                    loops(7 * way, 0.1);
                    loops(-3 * way, 0.08);
                    loops(0, 0.25);
                }
                String about = bump + " of its speed, " + about(finer, 0.12, 0.6);
                assertEquals(about, 0, Math.log(believed / lift.kV), 0.3);
                assertEquals(about, finer > 1, changes > 0);
            }
        }
    }

    /** At one speed, it could just as well be a slower one with something that helps it. So that can't change its mind. */
    @Test
    public void learnsNothingAtASteadySpeed() {
        for (double settles : new double[] {0.06, 0.12, 0.25}) {
            for (double volts : new double[] {3, 5, 9}) {
                for (int k = 0; k < 2; k++) {
                    build(1, settles, 0.6, false);
                    isWeighed(k == 0, false);
                    rough = 1;
                    loops(volts, 5);
                    assertEquals(volts + " V, weighed " + weighed + ", " + about(1, settles, 0.6), 0, changes);
                }
            }
        }
    }

    /** That is too short to be sure that it stands still. */
    @Test
    public void isNotConfusedWhenSomethingHoldsItForAMoment() {
        for (double finer : new double[] {1, 15}) {
            for (double seconds : new double[] {0.06, 0.1, 0.13, 0.2}) {
                build(finer, 0.12, 0.6, false);
                loops(4, 0.06);
                blocked = true;
                lift.speed = 0;
                loops(6, seconds);
                blocked = false;
                move(6, 0.3);
                move(-4, 0.2);
                String about = seconds + " s, " + about(finer, 0.12, 0.6);
                assertEquals(about, 0, Math.log(believed / lift.kV), finer == 1 ? 0.2 : 0.3);
            }
        }
    }
}
