package io.github.rejatkrishnan.lodestar.mechanism;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.hardware.MotorIO;
import java.util.function.DoubleSupplier;
import org.junit.Test;

/** The encoder stands still although the motor is pushed. The current of the motor has to tell why. */
public class EncoderWatchTest {
    private static final double BATTERY = 12.5;

    /** Amps at 12 V when something blocks it, and the top speed of its encoder. */
    private static final double[] GOBILDA = {9.2, 2800}, CORE_HEX = {4.4, 600};

    private static final class Motor implements MotorIO {
        DoubleSupplier amps;
        double ticks;
        int asked;

        @Override
        public void setPower(double power) {}

        @Override
        public void setReversed(boolean reversed) {}

        @Override
        public void setBrake(boolean brake) {}

        @Override
        public double ticks() {
            return ticks;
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
        public double amps() {
            asked++;
            return amps.getAsDouble();
        }
    }

    private final Motor motor = new Motor();
    private EncoderWatch watch;
    private double time;

    /**
     * Pushes for a second.
     *
     * @param own the volts that the motor makes by itself if it moves as it should
     * @return the seconds until it is clear that the encoder does not count, or NaN if that never happens
     */
    private double secondsUntilItKnows(double[] type, double given, double own, double missing, DoubleSupplier amps) {
        watch = new EncoderWatch(motor);
        motor.amps = amps;
        motor.asked = 0;
        for (double end = time + 1, began = time; time < end; time += 0.01) {
            if (watch.movesUnseen(given, BATTERY, own, missing, type[1], time)) return time - began;
        }
        return Double.NaN;
    }

    private static double draws(double[] type, double volts) {
        return type[0] * Math.abs(volts) / 12;
    }

    /** Nobody knows for sure whether a hub measures the current of the motor or the one of the battery. */
    @Test
    public void seesThatItMoves() {
        for (double[] type : new double[][] {GOBILDA, CORE_HEX}) {
            for (double given : new double[] {5, -5, 9, 12.5}) {
                double own = 0.8 * given, share = Math.abs(given) / BATTERY;
                assertEquals(given + " V", 0.02, secondsUntilItKnows(type, given, own, 20, () -> draws(type, given - own)), 0.021);
                assertEquals(given + " V", 0.02, secondsUntilItKnows(type, given, own, 20, () -> share * draws(type, given - own)), 0.021);
                assertFalse(watch.hasNoPower());
            }
        }
    }

    /** Motors that get hot draw a little less. */
    @Test
    public void doesNotBlameTheEncoderOfABlockedMotor() {
        for (double[] type : new double[][] {GOBILDA, CORE_HEX}) {
            for (double given : new double[] {5, -5, 9, 12.5}) {
                double share = Math.abs(given) / BATTERY;
                for (double hot : new double[] {1, 0.8}) {
                    assertEquals(Double.NaN, secondsUntilItKnows(type, given, 0.7 * given, 20, () -> hot * draws(type, given)), 0);
                    assertEquals(Double.NaN, secondsUntilItKnows(type, given, 0.7 * given, 20, () -> hot * share * draws(type, given)), 0);
                    assertFalse(watch.hasNoPower());
                    assertTrue("it asked " + motor.asked + " times, and each time takes a third of a loop", motor.asked < 12);
                }
            }
        }
    }

    @Test
    public void namesAMotorWithoutPower() {
        assertEquals(Double.NaN, secondsUntilItKnows(GOBILDA, 9, 6, 20, () -> 0.05), 0);
        assertTrue(watch.hasNoPower());
        motor.amps = () -> draws(GOBILDA, 3); // somebody has plugged it in
        for (int i = 0; i < 50; i++) watch.movesUnseen(9, BATTERY, 6, 20, 2800, time += 0.01);
        assertFalse(watch.hasNoPower());
    }

    /** Another motor or gravity goes on moving the mechanism, so the encoder counts. Only the current shows that the cable is in again. */
    @Test
    public void noticesNewPowerAlthoughItsEncoderCounts() {
        secondsUntilItKnows(GOBILDA, 9, 6, 20, () -> 0.05);
        assertTrue(watch.hasNoPower());
        for (int i = 0; i < 50; i++) watch.movesUnseen(9, BATTERY, 6, 0, 2800, time += 0.01);
        assertTrue("it is still off", watch.hasNoPower());
        motor.amps = () -> draws(GOBILDA, 3);
        for (int i = 0; i < 50; i++) watch.movesUnseen(9, BATTERY, 6, 0, 2800, time += 0.01);
        assertFalse(watch.hasNoPower());
    }

    /** A hub says now and then that a motor draws a little, although it draws nothing. */
    @Test
    public void isNotFooledByANoisyCurrent() {
        motor.amps = () -> motor.asked % 4 == 0 ? 0.4 : 0;
        watch = new EncoderWatch(motor);
        for (int i = 0; i < 300; i++) {
            watch.movesUnseen(9, BATTERY, 6, 20, 2800, time += 0.01);
            if (i > 20) assertTrue("after " + i, watch.hasNoPower());
        }
    }

    /** Only one of two motors has lost its cable. The other one still tells whether the mechanism moves. */
    @Test
    public void asksTheOtherMotorsToo() {
        Motor second = new Motor();
        motor.amps = () -> 0;
        second.amps = () -> draws(GOBILDA, 3);
        watch = new EncoderWatch(motor, second);
        boolean moves = false;
        for (int i = 0; i < 50; i++) moves |= watch.movesUnseen(9, BATTERY, 6, 20, 2800, time += 0.01);
        assertFalse(watch.hasNoPower());
        assertTrue(moves);
    }

    /** The first move of a lift goes against something. Its encoder stands still because the lift does. */
    @Test
    public void believesAnEncoderThatNeverCountedWhileItIsBlocked() {
        for (boolean blocked : new boolean[] {true, false}) {
            watch = new EncoderWatch(motor);
            motor.amps = () -> draws(GOBILDA, blocked ? 9 : 2);
            for (int i = 0; i < 400; i++) {
                watch.movesUnseen(9, BATTERY, 7, blocked || i > 5 ? 20 : 0, 2800, time += 0.01);
                watch.see(0, 9, 0, true, 0.01);
            }
            assertEquals(!blocked, watch.isSilent());
        }
    }

    @Test
    public void asksOnlyWhenItHelps() {
        // Nothing is missing.
        assertEquals(Double.NaN, secondsUntilItKnows(GOBILDA, 9, 6, 2, () -> draws(GOBILDA, 3)), 0);
        assertEquals(0, motor.asked);
        // It is only held there.
        assertEquals(Double.NaN, secondsUntilItKnows(GOBILDA, 2, 1.5, 20, () -> draws(GOBILDA, 0.5)), 0);
        assertEquals(0, motor.asked);
        // It has just begun to move, so it draws nearly as much as a blocked one.
        assertEquals(Double.NaN, secondsUntilItKnows(GOBILDA, 9, 1, 20, () -> draws(GOBILDA, 8)), 0);
        assertEquals(0, motor.asked);
    }

    /** Nobody can measure what a servo draws. Something may hold it one way, but hardly both ways. */
    @Test
    public void withoutACurrentItHasToBePushedBothWays() {
        motor.amps = () -> Double.NaN;
        watch = new EncoderWatch(motor);
        for (int i = 0; i < 300; i++) watch.see(0, 9, 0, true, 0.01);
        assertFalse(watch.isSilent());
        assertTrue(watch.hasNeverCounted());
        int back = 0;
        while (!watch.isSilent()) {
            watch.see(0, -9, 0, true, 0.01);
            assertTrue(back++ < 20);
        }
        assertTrue("after " + back + " loops", back > 10);
    }

    /** An analog encoder always trembles by a few ticks, also when its cable is off. */
    @Test
    public void tremblingIsNoCounting() {
        for (int ticks : new int[] {4, 9}) {
            motor.amps = () -> Double.NaN;
            motor.ticks = 0;
            watch = new EncoderWatch(motor);
            watch.trembles(0.6);
            for (int i = 0; i < 100; i++) {
                motor.ticks = i % 2 * ticks;
                watch.see(0, i < 50 ? 9 : -9, 0, true, 0.01);
            }
            assertEquals(ticks + " ticks", ticks < 6, watch.isSilent());
        }
    }

    /** When its cable makes contact again, a mechanism should find out quickly whether it does. */
    @Test
    public void afterAJumpItHasToCountSoon() {
        for (boolean counts : new boolean[] {true, false}) {
            motor.amps = () -> Double.NaN;
            motor.ticks = 0;
            watch = new EncoderWatch(motor);
            watch.hasJumped();
            int loops = 0;
            while (loops < 50 && !watch.isSilent()) {
                if (counts) motor.ticks += 2;
                watch.see(0, 9, 0, false, 0.01);
                loops++;
            }
            assertEquals(counts, !watch.isSilent());
            if (!counts) assertTrue("after " + loops + " loops", loops > 8 && loops < 14);
        }
    }

    /** Then it cannot know, so it blames nobody. */
    @Test
    public void copesWithAHubThatMeasuresNoCurrent() {
        assertEquals(Double.NaN, secondsUntilItKnows(GOBILDA, 9, 6, 20, () -> Double.NaN), 0);
        assertFalse(watch.hasNoPower());
        assertTrue("it asked " + motor.asked + " times", motor.asked < 12);
    }
}
