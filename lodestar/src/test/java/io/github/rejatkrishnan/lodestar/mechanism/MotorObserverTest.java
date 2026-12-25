package io.github.rejatkrishnan.lodestar.mechanism;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** What it knows without the encoder. How it follows the encoder is part of {@link PositionMotorTest}. */
public class MotorObserverTest {
    private static final double TICK = 0.02;

    private final MotorModel motor = new MotorModel();
    private final MotorObserver observer = new MotorObserver(motor);

    public MotorObserverTest() {
        motor.kS = 0.5;
        motor.kV = 0.2;
        motor.kA = 0.02;
        motor.delay = 0.02;
    }

    @Test
    public void knowsTheLeastItWasPushedWith() {
        double[] volts = {5, 8, 3, -4, -6};
        for (int i = 0; i < volts.length; i++) observer.sent(0.1 * i, volts[i], 0);
        assertEquals(8, observer.leastBetween(0.11, 0.19), 0);
        assertEquals(5, observer.leastBetween(0.05, 0.15), 0);
        assertEquals(3, observer.leastBetween(0.05, 0.29), 0);
        assertEquals("both ways", 0, observer.leastBetween(0.25, 0.35), 0);
        assertEquals(-4, observer.leastBetween(0.35, 0.45), 0);
        assertEquals("nobody knows what was before", 0, observer.leastBetween(-0.1, 0.05), 0);
        observer.sent(0.5, 0, 0);
        assertEquals("not pushed for a while", 0, observer.leastBetween(0.45, 0.55), 0);
    }

    /** The encoder's cable is off. The motor goes on, and stops at the end. */
    @Test
    public void goesOnWithoutTheEncoder() {
        observer.reset(0, 0);
        observer.highest = 10;
        double time = 0;
        for (; time < 0.3; time += 0.01) {
            observer.sent(time, 8, 0);
            observer.read(time, 0, TICK, true);
        }
        double expected = 0, speed = 0;
        for (double t = motor.delay; t < 0.29; t += 0.0001) {
            speed += (8 - 0.5 - 0.2 * speed) / 0.02 * 0.0001;
            expected += speed * 0.0001;
        }
        assertEquals(expected, observer.unseen, 0.2);
        assertEquals(expected, observer.missing(), 0.2);
        assertEquals(speed, observer.unseenSpeed, 0.3);
        observer.believeUnseen();
        observer.follow(time);
        assertTrue(observer.position() > expected);
        for (; time < 1; time += 0.01) {
            observer.sent(time, 8, 0);
            observer.follow(time);
            assertTrue(observer.position() <= 10);
        }
        assertEquals(10, observer.position(), 1e-9);
        assertEquals(0, observer.speed(), 1e-9);
    }

    /** As long as the encoder counts, nothing is missing. Not even with a wrong idea of the motor. */
    @Test
    public void missesNothingWhileTheEncoderCounts() {
        observer.reset(0, 0);
        double place = 0, speed = 0, time = 0, most = 0;
        for (int i = 0; i < 100; i++) {
            observer.sent(time, 8, 0);
            for (int k = 0; k < 100; k++) {
                if (time >= motor.delay) speed += (0.9 * 8 - 0.7 - 0.2 * speed) / 0.025 * 0.0001;
                place += speed * 0.0001;
                time += 0.0001;
            }
            observer.read(time, Math.rint(place / TICK) * TICK, TICK, false);
            most = Math.max(most, observer.missing());
        }
        assertEquals(0, most, 3 * TICK);
    }
}
