package io.github.rejatkrishnan.lodestar.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Twist;
import java.util.Random;
import java.util.function.DoubleSupplier;
import org.junit.Test;

/** A hub mostly takes 2 thousandths of a second to say what its encoders count, and now and then a lot longer. */
public class ReadTimeTest {
    private static final double USUAL = 0.002;

    @Test
    public void isSureAsLongAsTheHubTakesAsLongAsAlways() {
        ReadTime time = new ReadTime();
        for (int i = 0; i < 50; i++) {
            time.read(i * 0.01, i * 0.01 + USUAL);
            assertEquals(i * 0.01, time.at(), 1e-9);
            assertEquals(0, time.unsure(), 1e-9);
        }
        time.read(1, 1 + USUAL / 2);
        assertEquals("a quick answer is no worse", 0, time.unsure(), 1e-9);
    }

    /** It looked at the encoders before it was held up, or after that. The middle is never further off than half of it. */
    @Test
    public void goesByTheMiddleWhenItTakesLonger() {
        ReadTime time = new ReadTime();
        for (int i = 0; i < 50; i++) time.read(i * 0.01, i * 0.01 + USUAL);
        time.read(1, 1.008 + USUAL);
        assertEquals(1.004, time.at(), 1e-9);
        assertEquals(0.004, time.unsure(), 1e-9);
        time.read(1.02, 1.02 + USUAL);
        assertEquals("the next one is as sure as always", 0, time.unsure(), 1e-9);
    }

    @Test
    public void getsUsedToASlowerHub() {
        ReadTime time = new ReadTime();
        for (int i = 0; i < 50; i++) time.read(i * 0.01, i * 0.01 + USUAL);
        for (int i = 50; i < 150; i++) time.read(i * 0.01, i * 0.01 + 0.0045);
        assertTrue("unsure by " + time.unsure(), time.unsure() < 0.0001);
        time.read(2, 3); // but not to a whole second
        time.read(3.1, 3.1 + 0.0065);
        assertEquals(0.001, time.unsure(), 0.0002);
    }

    /** One moment is enough to make a wheel look a lot faster or slower than it is. The odometry has to say so. */
    @Test
    public void odometrySaysHowWrongItsSpeedMayBe() {
        for (int wheels = 2; wheels <= 4; wheels++) {
            Hub hub = new Hub();
            Odometry odometry = hub.odometry(wheels);
            odometry.update();
            double usual = 0, most = 0, mostWrong = 0;
            int late = 0, more = 0;
            for (int i = 0; i < 4000; i++) {
                hub.now += 0.006 + 0.008 * hub.random.nextDouble();
                boolean held = hub.random.nextInt(15) == 0;
                hub.held = held ? 0.003 + 0.009 * hub.random.nextDouble() : 0;
                odometry.update();
                if (i < 5) continue;
                double wrong = Math.abs(odometry.velocity().vx / Hub.SPEED - 1);
                // Three readings make a speed. It is a lot less likely that all of them are late than that one is.
                assertTrue(wheels + " wheels: wrong by " + wrong + ", said " + odometry.blur(), wrong < 1.74 * odometry.blur());
                usual = odometry.blur();
                if (held) late++;
                if (held && usual > 0.2) more++;
                most = Math.max(most, usual);
                mostWrong = Math.max(mostWrong, wrong);
            }
            assertTrue(wheels + " wheels: at most " + mostWrong + ", said up to " + most, mostWrong > 0.2 && most < 0.75);
            assertTrue(more + " of " + late, late > 200 && more > 0.7 * late);
            hub.held = 0;
            for (int i = 0; i < 5; i++) {
                hub.now += 0.010;
                odometry.update();
            }
            assertEquals("as unsure as always", 0.118, odometry.blur(), 0.002);
            assertEquals(Hub.SPEED, odometry.velocity().vx, 1e-6);
        }
    }

    /** All wheels of a robot that drives straight ahead at the same speed forever. Whoever reads the first encoder waits for the hub. */
    private static final class Hub {
        static final double SPEED = 60;

        final Random random = new Random(4);
        double now = 1, held, counted;

        Odometry odometry(int wheels) {
            DriveWheels driven = new DriveWheels(new boolean[4], 0.024, 0.021, 560);
            DoubleSupplier other = () -> wheels == 4 ? counted / driven.ahead : counted, still = () -> 0;
            DoubleSupplier first = () -> {
                boolean before = random.nextBoolean();
                now += USUAL / 2 + (before ? held : 0);
                counted = SPEED * now;
                now += USUAL / 2 + (before ? 0 : held);
                return other.getAsDouble();
            };
            PodCalibration pods = new PodCalibration(5, -5, 0, false, false, false);
            if (wheels == 2) return WheelOdometry.twoWheels(first, still, still, pods, () -> now);
            if (wheels == 3) return WheelOdometry.threeWheels(first, other, still, null, pods, () -> now);
            return new DriveWheelOdometry(new DoubleSupplier[] {first, other, other, other}, still, PodCalibration.none().with(driven), () -> now);
        }
    }
}
