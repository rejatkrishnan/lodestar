package io.github.rejatkrishnan.lodestar.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** Whether the encoders of the drive motors count what their own wheels do. */
public class CableCheckTest {
    private static final double LOOP = 0.01;

    private int[] cables;
    private CableCheck check;
    private double[] speeds;

    /** @param cables which wheel the encoder of each motor really counts */
    private void begin(int... cables) {
        this.cables = cables;
        check = new CableCheck();
        speeds = new double[4];
    }

    /** Each motor pushes its own wheel, which takes 0.15 s to follow. */
    private void drive(double[] powers, double seconds) {
        for (double t = 0; t < seconds; t += LOOP) {
            double[] rolled = new double[4];
            for (int i = 0; i < 4; i++) speeds[i] += LOOP / 0.15 * (70 * powers[i] - speeds[i]);
            for (int i = 0; i < 4; i++) rolled[i] = speeds[cables[i]] * LOOP;
            check.add(rolled, powers, LOOP);
        }
    }

    @Test
    public void findsEveryMixUp() {
        int found = 0;
        for (int code = 0; code < 256; code++) {
            int[] order = {code & 3, code >> 2 & 3, code >> 4 & 3, code >> 6};
            if ((1 << order[0] | 1 << order[1] | 1 << order[2] | 1 << order[3]) != 15) continue; // one is there twice
            begin(order);
            drive(new double[] {-0.4, 0.4, -0.4, 0.4}, 0.4);
            drive(new double[] {-0.5, 0.5, 0.5, -0.5}, 0.4);
            drive(new double[] {0.5, 0.5, 0.5, 0.5}, 0.4);
            boolean isRight = order[0] == 0 && order[1] == 1 && order[2] == 2;
            assertEquals(order[0] + " " + order[1] + " " + order[2] + " " + order[3], !isRight, check.areMixedUp());
            if (check.areMixedUp()) found++;
        }
        assertEquals(23, found);
    }

    /** A robot that stops as hard as it can drives its wheels against the way they roll, and one of them more than the others. */
    @Test
    public void aHardStopIsNoMixUp() {
        for (int one = 0; one < 4; one++) {
            begin(0, 1, 2, 3);
            for (int time = 0; time < 5; time++) {
                drive(new double[] {0.9, 0.9, 0.9, 0.9}, 0.15);
                double[] brakes = {-0.2, -0.2, -0.2, -0.2};
                brakes[one] = -1;
                drive(brakes, 0.12);
            }
            assertFalse("wheel " + one, check.areMixedUp());
        }
    }

    /** While the robot still brakes, somebody has pulled the cables. That shows as soon as it drives on. */
    @Test
    public void aStopDoesNotHideAMixUp() {
        begin(1, 0, 3, 2);
        drive(new double[] {0.9, 0.9, 0.9, 0.9}, 0.2);
        drive(new double[] {-1, -1, -1, -1}, 0.1);
        assertFalse(check.areMixedUp());
        drive(new double[] {-0.4, 0.4, -0.4, 0.4}, 0.5);
        assertTrue(check.areMixedUp());
    }
}
