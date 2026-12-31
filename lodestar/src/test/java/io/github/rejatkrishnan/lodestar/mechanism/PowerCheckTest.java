package io.github.rejatkrishnan.lodestar.mechanism;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.hardware.MotorIO;
import java.util.Random;
import org.junit.Test;

/** Motors on one shaft that draw what they should, or nothing. */
public class PowerCheckTest {
    private static final double LOOP = 0.01, DELAY = 0.02;

    /** What a hub says is off by a fifth, and a little more. */
    private static final class Motor implements MotorIO {
        private final Random random = new Random(4);
        double push, wrong = 1, offset;
        boolean off, silent;
        int asked, restarts;

        @Override
        public void setPower(double power) {}

        @Override
        public void setReversed(boolean reversed) {}

        @Override
        public void setBrake(boolean brake) {}

        @Override
        public double ticks() {
            return 0;
        }

        @Override
        public double readAt() {
            return 0;
        }

        @Override
        public double ticksPerSecond() {
            return 0;
        }

        @Override
        public int restarts() {
            return restarts;
        }

        @Override
        public double amps() {
            asked++;
            if (silent) return Double.NaN;
            return Math.max(0, wrong * (off ? 0 : 9.2 * Math.abs(push) / 12) + offset + 0.2 * random.nextGaussian());
        }
    }

    private Motor[] motors;
    private PowerCheck check;
    private double time;

    private void build(int count) {
        motors = new Motor[count];
        String[] names = new String[count];
        for (int i = 0; i < count; i++) {
            motors[i] = new Motor();
            names[i] = "m" + i;
        }
        check = new PowerCheck(motors, names);
        time = 0;
    }

    /** @return the seconds until it says something else than before, or NaN */
    private double push(double volts, double seconds) {
        String before = check.problem("lift");
        for (double began = time; time - began < seconds; time += LOOP) {
            check.see(volts, DELAY, time);
            for (Motor each : motors) each.push = volts;
            String now = check.problem("lift");
            if (before == null ? now != null : !before.equals(now)) return time - began;
        }
        return Double.NaN;
    }

    @Test
    public void namesTheOneWithoutPower() {
        for (int count = 2; count < 4; count++) {
            for (int dead = 0; dead < count; dead++) {
                build(count);
                motors[dead].off = true;
                assertEquals(DELAY + 0.02 + 2 * count * LOOP, push(9, 1), 0.02);
                assertEquals("lift's motor \"m" + dead + "\" gets no power. Check its cable. Until then lift is weaker.",
                        check.problem("lift"));
                motors[dead].off = false;
                push(0, 2);
                push(-9, 3);
                assertEquals("lift's motor \"m" + dead + "\" got no power for a moment. Check its cable.", check.problem("lift"));
            }
        }
    }

    /** The two inputs of a hub that measure the current are rarely the same. */
    @Test
    public void copesWithInexactCurrents() {
        for (double wrong : new double[] {0.7, 1, 1.4}) {
            for (double offset : new double[] {0, 0.5, 0.9}) {
                build(2);
                motors[1].wrong = wrong;
                motors[1].offset = offset;
                assertTrue(Double.isNaN(push(9, 5)));
                assertTrue(Double.isNaN(push(-5, 5)));
                motors[1].off = true;
                push(11, 5);
                assertTrue(wrong + " " + offset + " " + check.problem("lift"), check.problem("lift").startsWith("lift's motor \"m1\""));
            }
        }
    }

    /** A gentle push says nothing. One that has just begun, or turned around, doesn't show in the current yet. */
    @Test
    public void asksOnlyWhenItHelps() {
        build(2);
        motors[0].off = true;
        assertTrue(Double.isNaN(push(3, 1)));
        for (int i = 0; i < 100; i++) assertTrue(Double.isNaN(push(i % 2 == 0 ? 9 : -9, 0.025)));
        assertEquals(0, motors[0].asked + motors[1].asked);
        build(2);
        push(9, 30);
        assertTrue("an answer takes a third of a loop: " + motors[0].asked, motors[0].asked < 15);
        build(1);
        motors[0].off = true;
        push(9, 1);
        assertEquals("there is no other one to compare it with", 0, motors[0].asked);
    }

    /** Such as at a launcher that rubs, and needs all it can get in every other loop. Its motors draw as much as the loop before has told them. */
    @Test
    public void waitsUntilThePushIsSteady() {
        build(2);
        for (int i = 0; i < 500; i++) assertTrue(Double.isNaN(push(i % 2 == 0 ? 9 : 5, LOOP / 2)));
        assertEquals(0, motors[0].asked + motors[1].asked);
        motors[1].off = true;
        for (int i = 0; i < 100; i++) push(12 - 0.06 * i, LOOP / 2); // it gets quicker, so it pushes less and less
        assertTrue(check.problem("lift"), check.problem("lift").startsWith("lift's motor \"m1\""));
    }

    /** Their hub did not answer for a second, or had no power for a moment. Then its motors don't all begin to push again at once. */
    @Test
    public void waitsWhenTheirHubWasAway() {
        for (boolean restarts : new boolean[] {true, false}) {
            build(2);
            assertTrue(Double.isNaN(push(9, 0.035)));
            if (!restarts) time += 1;
            else for (Motor each : motors) each.restarts++;
            motors[0].off = true;
            assertTrue("restarts " + restarts, Double.isNaN(push(9, 0.035)));
            motors[0].off = false;
            assertTrue(Double.isNaN(push(9, 5)));
        }
    }

    /** When none of them has power, or a hub does not answer, it is not the cable of one of them. */
    @Test
    public void namesNobodyWhenItIsNotClear() {
        build(2);
        motors[0].off = motors[1].off = true;
        push(9, 2);
        assertNull(check.problem("lift"));
        build(2);
        motors[0].silent = true;
        push(9, 2);
        assertNull(check.problem("lift"));
    }

    /** After a check has turned on each of them for a moment. */
    @Test
    public void knowsTheOneThatHasDrawnNothing() {
        assertEquals(1, PowerCheck.dead(new double[] {2.4, 0.1}));
        assertEquals(0, PowerCheck.dead(new double[] {0.3, 2.4, 2.2}));
        assertEquals(-1, PowerCheck.dead(new double[] {2.4, 1.3})); // one of them had more to do
        assertEquals(-1, PowerCheck.dead(new double[] {0.4, 0.05})); // a hub isn't that exact
        assertEquals(-1, PowerCheck.dead(new double[] {2.4}));
        assertEquals(-1, PowerCheck.dead(new double[] {Double.NaN, Double.NaN}));
    }
}
