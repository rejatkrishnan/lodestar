package io.github.rejatkrishnan.lodestar.mechanism;

import static org.junit.Assert.assertEquals;

import io.github.rejatkrishnan.lodestar.hardware.MotorIO;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.sim.SimMotor;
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
            m.brakesItself = i % 2 > 0; // as in many servos
            double free = 12 / m.kV;
            m.speed = random.nextInt(4) == 0 ? 0 : (random.nextDouble() * 2 - 1) * free;
            double given = random.nextInt(4) == 0 ? 0 : random.nextDouble() * 24 - 12;
            double hold = random.nextDouble() * 6 - 3, seconds = random.nextDouble() * 0.2;
            double x = 0, v = m.speed, dt = 5e-6;
            String which = "run " + i + ": " + given + " V, against " + hold + " V, from " + v + " of " + free;
            for (double t = 0; t < seconds; t += dt) {
                boolean coasts = given * v > 0 && Math.abs(given) < m.kV * Math.abs(v) && !m.brakesItself;
                double push = coasts ? 0 : given - m.kV * v;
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

    /** Then a simulated lift is as quick as the real one that was tuned. */
    @Test
    public void simulatedMotorsMoveLikeIt() {
        Random random = new Random(2);
        SimConfig battery = new SimConfig();
        battery.batteryVolts = 12;
        battery.batteryResistance = 0;
        for (int i = 0; i < 200; i++) {
            MotorModel m = new MotorModel();
            m.kS = random.nextDouble() * 1.5;
            m.kV = 0.01 + random.nextDouble() * 0.5;
            m.kA = m.kV * (0.03 + random.nextDouble() * 0.3);
            m.loss = random.nextDouble() * 0.4;
            m.delay = 0.03 * random.nextDouble();
            SimHardware hardware = new SimHardware(battery, i);
            MotorIO first = hardware.motor("first"), second = hardware.motor("second");
            SimMotor[] all = {hardware.simMotor("first"), hardware.simMotor("second")};
            all[1].joinShaft(all[0], false);
            double size = 1 + 100 * random.nextDouble(), free = 12 / m.kV, hold = random.nextDouble() * 6 - 3;
            all[0].pull = hold / 12;
            m.match(all, size);
            double before = 0;
            for (int k = 0; k < 4; k++) {
                double given = random.nextInt(4) == 0 ? 0 : random.nextDouble() * 24 - 12, seconds = 0.05 + 0.2 * random.nextDouble();
                first.setPower(given / 12);
                second.setPower(given / 12);
                hardware.advance(seconds);
                m.move(before, hold, m.delay);
                m.move(given, hold, seconds - m.delay);
                before = given;
                String which = "run " + i + ", part " + k + ": " + given + " V, against " + hold + " V";
                assertEquals(which, m.position, all[0].truePosition() / size, 0.003 * free);
            }
        }
    }

    @Test
    public void aCopyMovesInTheSameWay() {
        for (boolean brakes : new boolean[] {true, false}) {
            MotorModel m = new MotorModel();
            m.kV = 0.1;
            m.kA = 0.01;
            m.kS = 0.5;
            m.loss = 0.2;
            m.brakesItself = brakes;
            m.speed = 100;
            MotorModel same = m.copy();
            m.move(3, 0, 0.05);
            same.move(3, 0, 0.05);
            assertEquals(m.speed, same.speed, 0);
            assertEquals(m.position, same.position, 0);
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
