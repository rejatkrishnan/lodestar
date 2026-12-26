package io.github.rejatkrishnan.lodestar.mechanism;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.Random;
import org.junit.Before;
import org.junit.Test;

/** A wheel whose encoder has 28 ticks in a turn, on a hub that answers up to a millisecond too early or too late. */
public class WheelObserverTest {
    private static final double LOOP = 0.01, TICK = 60.0 / 28;

    private final Random random = new Random(5);
    private final MotorModel real = new MotorModel(), known = new MotorModel();
    private WheelObserver wheel;
    private double time, volts, load;

    @Before
    public void build() {
        real.kS = known.kS = 0.4;
        real.kV = known.kV = 0.0019;
        real.kA = known.kA = 0.6 * real.kV;
        known.delay = 0.02;
        wheel = new WheelObserver(known);
    }

    private final double[] onTheWay = new double[2];

    /** One loop: reads the encoder, sends the volts, and lets the real wheel go on. They reach it two loops later. */
    private void loop(double newVolts) {
        wheel.read(time, place(), TICK);
        wheel.sent(time, newVolts);
        volts = onTheWay[0];
        onTheWay[0] = onTheWay[1];
        onTheWay[1] = newVolts;
        real.move(volts, load, LOOP);
        time += LOOP;
    }

    /** What the encoder says. */
    private double place() {
        double late = Math.max(-0.001, Math.min(0.001, 0.0004 * random.nextGaussian()));
        return Math.rint((real.position + real.speed * late) / TICK) * TICK;
    }

    @Test
    public void knowsTheSpeed() {
        wheel.begin(0, 0, 0);
        double worst = 0, sum = 0;
        for (int i = 0; i < 1000; i++) {
            loop(i < 60 ? 12 : 6.1);
            if (i < 100) continue;
            double off = wheel.speedAt(time) - real.speed;
            worst = Math.max(worst, Math.abs(off));
            sum += off * off;
        }
        assertEquals(0, Math.sqrt(sum / 900), 8);
        assertEquals(0, worst, 25);
        assertTrue("nothing has touched it", wheel.changed < 0);
    }

    /** The guess may be three times too heavy or too light. */
    @Test
    public void findsTheWeight() {
        for (double wrong : new double[] {0.33, 0.6, 1.7, 3}) {
            build();
            known.kA = wrong * real.kA;
            real.position = real.speed = time = onTheWay[0] = onTheWay[1] = 0;
            wheel.begin(0, 0, 0.15);
            for (int i = 0; i < 30; i++) loop(12);
            assertEquals("guessed " + wrong, 1, known.kA / real.kA, 0.1);
            assertEquals("guessed " + wrong, real.speed, wheel.speedAt(time), 60);
        }
    }

    /** Nobody has said what gearbox it has, so its top speed may be seven times slower or three times faster than the guess. */
    @Test
    public void findsTheTopSpeed() {
        for (double wrong : new double[] {0.14, 0.2, 0.35, 0.6, 0.8, 1, 1.25, 1.7, 2.9}) {
            for (double heavy : new double[] {0.25, 0.6, 1.3}) {
                build();
                known.kV = wrong * real.kV;
                known.kA = 0.4 * known.kV;
                known.delay = 0.015;
                real.kA = heavy * real.kV;
                real.position = real.speed = time = onTheWay[0] = onTheWay[1] = 0;
                wheel.begin(0, 0, 0.7);
                String about = "guessed " + wrong + ", and it needs " + heavy + " s";
                for (int i = 0; i < 25 + 60 * heavy; i++) loop(12);
                assertEquals(about, real.speed, wheel.speedAt(time), 60);
                for (int i = 0; i < 150; i++) loop(5);
                for (int i = 0; i < 100; i++) loop(9);
                assertEquals(about, real.speed, wheel.speedAt(time), 25);
                assertEquals(about, 1, known.kV / real.kV, 0.06);
            }
        }
    }

    /** A warm motor needs fewer volts, and dry bearings need more. */
    @Test
    public void learnsWhatTheModelDoesNotKnow() {
        wheel.begin(0, 0, 0);
        for (double extra : new double[] {0.5, -0.3}) {
            load = extra;
            for (int i = 0; i < 400; i++) loop(6.5);
            assertEquals(extra, wheel.load, 0.1);
            assertEquals(real.speed, wheel.speedAt(time), 15);
        }
    }

    @Test
    public void noticesABall() {
        wheel.begin(0, 0, 0);
        for (int i = 0; i < 300; i++) loop(6.1);
        for (int ball = 0; ball < 20; ball++) {
            for (int i = 0; i < 40; i++) loop(6.1);
            double load = wheel.load;
            real.speed *= 0.88;
            for (int i = 0; i < 6; i++) loop(6.1);
            assertEquals("ball " + ball, 0.06, time - wheel.changed, 0.05);
            for (int i = 0; i < 4; i++) loop(6.1);
            assertEquals("ball " + ball, real.speed, wheel.speedAt(time), 90);
            assertEquals("it has not become harder to turn", load, wheel.load, 0.15);
        }
    }

    /** From then on it only follows the model, and goes on with the encoder where that is by then. */
    @Test
    public void goesOnWithoutReadings() {
        wheel.begin(0, 0, 0);
        for (int i = 0; i < 300; i++) loop(6.1);
        for (int i = 0; i < 100; i++) {
            wheel.follow(time);
            wheel.sent(time, i < 50 ? 8 : 5);
            real.move(onTheWay[0], 0, LOOP);
            onTheWay[0] = onTheWay[1];
            onTheWay[1] = i < 50 ? 8 : 5;
            time += LOOP;
        }
        assertEquals(real.speed, wheel.speedAt(time), 30);
        real.position -= 1234;
        wheel.isAt(time, real.position, TICK);
        loop(5);
        assertEquals(real.speed, wheel.speedAt(time), 40);
    }

    /** If it took the first reading for more exact than it is, it would later believe that something is wrong with its model. */
    @Test
    public void saysHowFarOffItMayBeAfterItsHubWasSilent() {
        wheel.begin(0, 0, 0);
        double sum = 0;
        for (int i = 0; i < 300; i++) {
            for (int k = 0; k < 20; k++) loop(6.1);
            wheel.goesOn(time, place(), real.speed * (1 + 0.1 * random.nextGaussian()), 0.1 * real.speed, TICK);
            for (int k = 0; k < 3; k++) loop(6.1);
            sum += Math.pow((wheel.speedAt(time) - real.speed) / wheel.doubt(), 2);
        }
        assertEquals(1, Math.sqrt(sum / 300), 0.15);
    }
}
