package io.github.rejatkrishnan.lodestar.control;

import static org.junit.Assert.assertEquals;

import java.util.Random;
import org.junit.Test;

/** What a battery has inside, from how far its voltage falls when motors push. */
public class BatteryModelTest {
    private static final double OPEN = 12.8;

    private final BatteryModel battery = new BatteryModel();
    private final Random random = new Random(1);
    private double time;

    /** Drives for so many seconds, now with less power and now with more. An intake or a flywheel helps to pull on the battery meanwhile. */
    private void drives(double seconds, double sag, double helps) {
        for (double end = time + seconds; time < end; time += BatteryModel.EVERY) {
            double wheels = 40 * random.nextDouble(), others = wheels > 20 ? helps : 0;
            battery.others(others);
            battery.read(time, OPEN - sag * (wheels + others) + 0.05 * random.nextGaussian(), wheels);
        }
    }

    @Test
    public void findsOutWhatTheBatteryHasInside() {
        for (int i = 0; i < 50; i++) battery.read(time += BatteryModel.EVERY, OPEN + 0.05 * random.nextGaussian(), 0);
        assertEquals("nothing has pulled on it yet", 0, battery.ohms(), 0);
        drives(20, 0.08, 0);
        double good = battery.ohms();
        assertEquals(1.55 * 0.08, good, 0.02);
    }

    /** Whatever else pulls on the battery at the same time doesn't make it look older. */
    @Test
    public void knowsWhatElsePullsOnTheBattery() {
        drives(20, 0.08, 15);
        assertEquals(1.55 * 0.08, battery.ohms(), 0.02);
        battery.others(15);
        assertEquals("volts", OPEN - 0.08 * (10 + 15), battery.under(10), 0.3);
    }
}
