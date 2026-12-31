package io.github.rejatkrishnan.lodestar.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.control.DriveModel;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import org.junit.Test;

/** How a robot turns on its way. */
public class TurningTest {
    private static final int LEG = 60;

    /** 60 inches ahead, and then 60 to the left. Returns the heading at each inch, in degrees. */
    private static double[] aroundACorner(Caution caution) {
        int n = 2 * LEG + 1;
        double[] x = new double[n], y = new double[n], s = new double[n];
        for (int i = 0; i < n; i++) {
            x[i] = Math.min(i, LEG);
            y[i] = Math.max(0, i - LEG);
            s[i] = i;
        }
        double[] headings = new Turning(DriveModel.untuned(), 12.5, 150, caution).plan(x, y, s, 0, Math.PI / 2, 0, (distance, px, py, c, d) -> 0);
        for (int i = 0; i < n; i++) headings[i] = Math.toDegrees(headings[i]);
        return headings;
    }

    /** Its camera is at the front. So it turns before it is at the corner, to see who is behind that. */
    @Test
    public void looksWhereItsWayGoes() {
        double[] headings = aroundACorner(direction -> Math.abs(Angles.wrap(direction)) < 0.45 ? 200 : 25);
        for (int i = 0; i < 2 * LEG - 40; i += 5) {
            double x = Math.min(i, LEG), y = Math.max(0, i - LEG), later = i + 40, toX = Math.min(later, LEG), toY = Math.max(0, later - LEG);
            double looks = Math.toDegrees(Math.atan2(toY - y, toX - x));
            if (i >= 15) assertEquals("degrees " + i + " in along its way", looks, headings[i], 35);
        }
        assertEquals("degrees at its goal", 90, headings[2 * LEG], 1);
        assertTrue("20 in before the corner it faces " + headings[LEG - 20], headings[LEG - 20] > 20);
    }
}
