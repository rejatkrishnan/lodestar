package io.github.rejatkrishnan.lodestar.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import org.junit.Test;

/** Draws pictures of a floor with things on it, pixel by pixel, and checks what is found in them. */
public class FloorScanTest {
    private static final int WIDTH = 160, HEIGHT = 90;
    private static final double FOCAL = 80 / Math.tan(Math.toRadians(35));
    private static final CameraMount MOUNT = CameraMount.at(7, 0, 9).pitchUp(-8);

    /** A box on the floor: middle ahead, middle left, half size, height, and its color. */
    private static final class Box {
        final double ahead, left, half, height;
        final int[] color;

        Box(double ahead, double left, double half, double height, int... color) {
            this.ahead = ahead;
            this.left = left;
            this.half = half;
            this.height = height;
            this.color = color;
        }
    }

    private static byte[] picture(double light, long seed, Box... boxes) {
        Random r = new Random(seed);
        byte[] rgb = new byte[WIDTH * HEIGHT * 3];
        double[] p = new double[3];
        for (int row = 0; row < HEIGHT; row++) {
            for (int col = 0; col < WIDTH; col++) {
                MOUNT.toRobot(1, (WIDTH / 2.0 - col - 0.5) / FOCAL, (HEIGHT / 2.0 - row - 0.5) / FOCAL, p);
                double dx = p[0] - 7, dy = p[1], dz = p[2] - 9;
                double best = dz < 0 ? -9 / dz : 1e9;
                int[] color = dz < 0 ? new int[] {92, 93, 97} : new int[] {200, 205, 210};
                if (dz < 0) {
                    double x = 7 + dx * best;
                    if (x > 30 && x < 31.5) color = new int[] {190, 30, 40}; // a strip of red tape
                    if (Math.hypot(x - 7, dy * best) > 130) color = new int[] {190, 190, 195};
                }
                for (Box b : boxes) {
                    double t0 = 0, t1 = 1e9;
                    double[] from = {7, 0, 9}, way = {dx, dy, dz};
                    double[] low = {b.ahead - b.half, b.left - b.half, 0}, high = {b.ahead + b.half, b.left + b.half, b.height};
                    for (int k = 0; k < 3; k++) {
                        double a = (low[k] - from[k]) / way[k], c = (high[k] - from[k]) / way[k];
                        t0 = Math.max(t0, Math.min(a, c));
                        t1 = Math.min(t1, Math.max(a, c));
                    }
                    if (t0 < t1 && t0 < best) {
                        best = t0;
                        color = b.color;
                    }
                }
                for (int k = 0; k < 3; k++) {
                    double v = color[k] * light + 4 * r.nextGaussian();
                    rgb[(row * WIDTH + col) * 3 + k] = (byte) (int) Math.max(0, Math.min(255, v));
                }
            }
        }
        return rgb;
    }

    private static List<RobotSighting> look(double light, long seed, Box... boxes) {
        FloorScan scan = new FloorScan(WIDTH, HEIGHT, MOUNT, FOCAL);
        scan.learn(picture(light, seed + 1));
        assertTrue(scan.hasLearned());
        List<RobotSighting> out = new ArrayList<>();
        FloorScan.group(0, scan.scan(picture(light, seed, boxes)), (t, a, l) -> a > 100, out);
        return out;
    }

    @Test
    public void findsRobotsOfAnyColor() {
        int[][] colors = {{200, 30, 30}, {30, 50, 190}, {25, 25, 28}, {215, 215, 220}, {230, 190, 40}};
        for (int[] color : colors) {
            for (double light : new double[] {0.6, 1, 1.4}) {
                for (double ahead : new double[] {30, 45, 65}) {
                    List<RobotSighting> seen = look(light, 3, new Box(ahead, 5, 8, 13, color));
                    assertEquals("color " + color[0] + " light " + light + " at " + ahead, 1, seen.size());
                    assertEquals(ahead - 8, seen.get(0).ahead, 1 + ahead * 0.04);
                    // Up close, part of it is outside the picture.
                    assertEquals("color " + color[0] + " light " + light + " at " + ahead, 5, seen.get(0).left, ahead < 40 ? 4 : 2.5);
                }
            }
        }
    }

    @Test
    public void leavesBallsTapeAndEmptyFloorAlone() {
        for (int seed = 0; seed < 20; seed++) {
            assertEquals(0, look(1, seed).size());
            assertEquals(0, look(1, seed, new Box(28, 3, 1.4, 2.8, 235, 200, 30),
                    new Box(40, -8, 1.8, 3.6, 190, 30, 30), new Box(33, -3, 1.4, 2.8, 235, 200, 30)).size());
        }
    }

    @Test
    public void tellsTwoRobotsApart() {
        assertEquals(2, look(1, 5, new Box(40, 14, 7, 14, 30, 30, 30), new Box(60, -14, 7, 14, 200, 40, 40)).size());
    }
}
