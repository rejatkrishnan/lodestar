package io.github.rejatkrishnan.lodestar.mechanism;

import static org.junit.Assert.assertEquals;

import java.util.Random;
import org.junit.Test;

public class MotorModelTest {
    /** Formulas for the whole way against a million tiny steps. */
    @Test
    public void agreesWithTinySteps() {
        Random random = new Random(1);
        for (int i = 0; i < 400; i++) {
            MotorModel m = new MotorModel();
            m.kS = random.nextDouble() * 1.5;
            m.kV = 0.01 + random.nextDouble() * 0.5;
            m.kA = m.kV * (0.03 + random.nextDouble() * 0.3);
            m.loss = random.nextDouble() * 0.4;
            double free = 12 / m.kV;
            m.speed = random.nextInt(4) == 0 ? 0 : (random.nextDouble() * 2 - 1) * free;
            double given = random.nextInt(4) == 0 ? 0 : random.nextDouble() * 24 - 12;
            double hold = random.nextDouble() * 6 - 3, seconds = random.nextDouble() * 0.2;
            double x = 0, v = m.speed, dt = 5e-6;
            String which = "run " + i + ": " + given + " V, against " + hold + " V, from " + v + " of " + free;
            for (double t = 0; t < seconds; t += dt) {
                double push = given * v > 0 && Math.abs(given) < m.kV * Math.abs(v) ? 0 : given - m.kV * v;
                if (v == 0) {
                    double left = push - hold;
                    if (Math.abs(left) > m.kS + m.loss * Math.abs(push)) {
                        v = (left - Math.signum(left) * (m.kS + m.loss * Math.abs(push))) / m.kA * dt;
                    }
                } else {
                    double way = Math.signum(v);
                    double after = v + (push * (1 - m.loss * Math.signum(push * v)) - hold - m.kS * way) / m.kA * dt;
                    v = after * way < 0 ? 0 : after;
                }
                x += v * dt;
            }
            m.move(given, hold, seconds);
            assertEquals(which, v, m.speed, 0.004 * free);
            assertEquals(which, x, m.position, 0.0006 * free);
        }
    }

    @Test
    public void knowsTheVoltsForAPush() {
        MotorModel m = new MotorModel();
        m.kV = 0.1;
        m.loss = 0.2;
        assertEquals("speeding up", 5 + 2 / 0.8, m.voltsFor(2, 50), 1e-9);
        assertEquals("braking", 5 - 2 / 1.2, m.voltsFor(-2, 50), 1e-9);
    }
}
