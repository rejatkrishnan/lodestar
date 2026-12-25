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
        int asked;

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

    /** Then it cannot know, so it blames nobody. */
    @Test
    public void copesWithAHubThatMeasuresNoCurrent() {
        assertEquals(Double.NaN, secondsUntilItKnows(GOBILDA, 9, 6, 20, () -> Double.NaN), 0);
        assertFalse(watch.hasNoPower());
        assertTrue("it asked " + motor.asked + " times", motor.asked < 12);
    }
}
