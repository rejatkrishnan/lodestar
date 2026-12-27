package io.github.rejatkrishnan.lodestar.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Twist;
import java.util.Random;
import org.junit.Test;

public class SpeedometerTest {
    /** A robot that speeds up. Each reading comes a little earlier or later than the clock says. Returns the worst error in in/s. */
    private static double worst(double loop, double late) {
        Speedometer speedometer = new Speedometer();
        Random random = new Random(3);
        double worst = 0, was = 0;
        speedometer.start(0);
        for (int i = 1; i * loop < 0.5; i++) {
            double time = i * loop, moment = time + late * random.nextGaussian(), at = 60 * moment * moment;
            Twist v = speedometer.moved(time, at - was, was - at, 0.1 * (at - was));
            was = at;
            assertEquals(v.vx, -v.vy, 1e-9);
            assertEquals(v.vx, 10 * v.omega, 1e-9);
            // It says how fast the robot was in the middle of the time that it looks at.
            worst = Math.max(worst, Math.abs(v.vx - 120 * (time - Math.max(loop, 0.012) / 2)));
        }
        return worst;
    }

    @Test
    public void isAsExactWithQuickLoops() {
        for (double loop : new double[] {0.001, 0.003, 0.005, 0.008, 0.012, 0.020, 0.040}) {
            assertTrue("loops of " + loop, worst(loop, 0) < 0.8);
            assertTrue("loops of " + loop + ", rough readings", worst(loop, 0.0006) < 16);
        }
    }

    /** Then it cannot look back that far, but what it says is still true. */
    @Test
    public void doesNotMindLoopsThatAreFarTooQuick() {
        Speedometer speedometer = new Speedometer();
        speedometer.start(5);
        for (int i = 1; i < 200; i++) assertEquals(30, speedometer.moved(5 + i * 0.0002, 30 * 0.0002, 0, 0).vx, 1e-6);
    }

    @Test
    public void saysHowFarOffItMayBe() {
        Speedometer speedometer = new Speedometer();
        speedometer.start(0);
        assertEquals(0, speedometer.blur(), 0);
        for (int i = 1; i <= 10; i++) {
            speedometer.moved(i * 0.010, 1, 0, 0);
            if (i > 1) assertEquals("two readings, 12 ms apart, and each up to 1 ms off", 0.118, speedometer.blur(), 0.001);
        }
        speedometer.moved(0.110, 0.005, 1, 0, 0);
        assertEquals("nobody knows when the last reading was", 0.43, speedometer.blur(), 0.01);
        speedometer.moved(0.122, 1, 0, 0);
        assertEquals("it still counts from that one", 0.43, speedometer.blur(), 0.01);
        speedometer.moved(0.134, 1, 0, 0);
        assertEquals("that is long ago", 0.118, speedometer.blur(), 0.001);
    }

    @Test
    public void forgetsWhatWasBeforeItBegan() {
        Speedometer speedometer = new Speedometer();
        speedometer.start(0);
        for (int i = 1; i < 20; i++) speedometer.moved(i * 0.004, 0.2, 0, 0);
        speedometer.start(1);
        assertEquals(10, speedometer.moved(1.004, 0.04, 0, 0).vx, 1e-9);
        assertEquals(10, speedometer.moved(1.008, 0.04, 0, 0).vx, 1e-9);
    }
}
