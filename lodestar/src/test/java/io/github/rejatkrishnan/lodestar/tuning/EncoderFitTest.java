package io.github.rejatkrishnan.lodestar.tuning;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;

import io.github.rejatkrishnan.lodestar.localization.DriveWheels;
import java.util.Random;
import org.junit.Test;

/** What drives in all directions say about the encoders of the drive motors. */
public class EncoderFitTest {
    private static final double[] LEFT = {-1, 1, 1, -1}, TURN = {-1, 1, -1, 1};

    /** Ticks for an inch ahead, for an inch to the left and for a radian. */
    private double ahead = 42, left = 48, turning = 570;

    private final boolean[] reversed = {true, false, false, true};
    private int[] cables = {0, 1, 2, 3};

    /** Drives like Auto Tune: some straight, some sideways, and some turns, none of them quite exactly. */
    private DriveWheels fit(int drives) {
        Random random = new Random(1);
        EncoderFit fit = new EncoderFit(false);
        for (int k = 0; k < drives; k++) {
            double x = k % 3 == 0 ? 36 : random.nextGaussian(), y = k % 3 == 1 ? -36 : random.nextGaussian();
            double turn = k % 3 == 2 ? 3 : 0.05 * random.nextGaussian();
            double[] ticks = new double[4];
            for (int i = 0; i < 4; i++) {
                int w = cables[i];
                if (w < 0) continue;
                double slips = 1 + 0.01 * random.nextGaussian();
                ticks[i] = Math.rint((reversed[w] ? -1 : 1) * slips * (ahead * x + LEFT[w] * left * y + TURN[w] * turning * turn));
            }
            fit.add(x, y, turn, ticks);
        }
        return fit.result();
    }

    @Test
    public void findsHowTheyCount() {
        DriveWheels found = fit(24);
        assertArrayEquals(reversed, found.reversed);
        assertEquals(1 / ahead, found.ahead, 0.01 / ahead);
        assertEquals(1 / left, found.sideways, 0.01 / left);
        assertEquals(turning, found.turning, 0.01 * turning);
    }

    /** A robot that believed one of these would run away as soon as its odometry fails. */
    @Test
    public void doesNotTrustWhatIsPluggedInWrong() {
        cables = new int[] {0, 1, 2, -1};
        assertNull("one cable is off", fit(24));
        cables = new int[] {1, 0, 2, 3};
        assertNull("two are mixed up", fit(24));
        cables = new int[] {-1, -1, -1, -1};
        assertNull("none is plugged in", fit(24));
        cables = new int[] {0, 1, 2, 3};
        left = 0;
        assertNull("these are not mecanum wheels", fit(24));
    }

    @Test
    public void saysNothingBeforeItHasSeenEnough() {
        assertNull(fit(0));
        assertNull(fit(2)); // it has not turned yet
    }
}
