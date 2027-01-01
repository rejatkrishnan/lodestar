package io.github.rejatkrishnan.lodestar.hardware;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** A motor whose encoder sits somewhere else, such as on the shaft of an arm. */
public class EncodedMotorTest {
    private double power;
    private boolean reversed, brakes;

    private final MotorIO motor = new MotorIO() {
        @Override
        public void setPower(double newPower) {
            power = newPower;
        }

        @Override
        public void setReversed(boolean isReversed) {
            reversed = isReversed;
        }

        @Override
        public void setBrake(boolean brake) {
            brakes = brake;
        }

        @Override
        public double amps() {
            return 4;
        }

        @Override
        public double ticks() {
            return 1;
        }

        @Override
        public double readAt() {
            return 2;
        }

        @Override
        public double ticksPerSecond() {
            return 3;
        }
    };

    private final EncoderIO encoder = new EncoderIO() {
        @Override
        public double ticks() {
            return 500;
        }

        @Override
        public double hubTicks() {
            return 400;
        }

        @Override
        public double ticksPerSecond() {
            return 50;
        }

        @Override
        public double readAt() {
            return 7;
        }

        @Override
        public boolean readOnTime() {
            return false;
        }

        @Override
        public boolean answers() {
            return false;
        }

        @Override
        public int restarts() {
            return 2;
        }

        @Override
        public double lostAt() {
            return 6;
        }

        @Override
        public int jumps() {
            return 5;
        }

        @Override
        public double turn() {
            return 1024;
        }
    };

    @Test
    public void asksTheEncoderForItsPlaceAndTheMotorForTheRest() {
        EncodedMotor both = new EncodedMotor(motor, encoder);
        both.setPower(0.4);
        both.setBrake(true);
        assertEquals(0.4, power, 0);
        assertTrue(brakes);
        assertEquals(4, both.amps(), 0);
        assertEquals("nobody knows which gears are in between", Double.NaN, both.topTicksPerSecond(), 0);
        assertEquals(7, both.readAt(), 0);
        assertFalse(both.readOnTime());
        assertFalse(both.answers());
        assertEquals(2, both.restarts());
        assertEquals(6, both.lostAt(), 0);
        assertEquals(5, both.jumps());
        assertEquals(1024, both.turn(), 0);
        for (boolean faces : new boolean[] {false, true}) {
            both.setReversed(faces);
            assertEquals(faces, reversed);
            double way = faces ? -1 : 1;
            assertEquals("both of them turn around", way * 500, both.ticks(), 0);
            assertEquals(way * 400, both.hubTicks(), 0);
            assertEquals(way * 50, both.ticksPerSecond(), 0);
        }
    }
}
