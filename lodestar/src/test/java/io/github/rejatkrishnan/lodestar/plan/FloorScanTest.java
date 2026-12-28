package io.github.rejatkrishnan.lodestar.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Random;
import org.junit.Test;

/** Draws pictures of a floor with things on it, pixel by pixel, and checks what is found in them. */
public class FloorScanTest {
    private static final int WIDTH = 160, HEIGHT = 90;
    private static final double FOCAL = 80 / Math.tan(Math.toRadians(35));
    private static final CameraMount MOUNT = CameraMount.at(7, 0, 9).pitchUp(-8);

    /** A box: middle ahead, middle left, half size, height, its color, by how many radians it is turned to the left, and inches above the floor. */
    private static final class Box {
        final double ahead, left, half, height;
        final int[] color;
        double turned, above;

        Box(double ahead, double left, double half, double height, int... color) {
            this.ahead = ahead;
            this.left = left;
            this.half = half;
            this.height = height;
            this.color = color;
        }

        Box turned(double radians) {
            turned = radians;
            return this;
        }

        Box above(double inches) {
            above = inches;
            return this;
        }

        /** What the simulator needs to know of it. */
        double[] asThing() {
            return new double[] {ahead, left, half, half, turned, above};
        }
    }

    /** The frame of a robot that is 16 inches square and an inch above the floor, and its four wheels. */
    private static Box[] onWheels(double ahead, double left, double turned) {
        Box[] all = new Box[5];
        all[0] = new Box(ahead, left, 8, 14, 30, 40, 60).turned(turned).above(1);
        double c = Math.cos(turned), s = Math.sin(turned);
        for (int i = 0; i < 4; i++) {
            double x = i < 2 ? 5.6 : -5.6, y = i % 2 == 0 ? 7 : -7;
            all[i + 1] = new Box(ahead + x * c - y * s, left + x * s + y * c, 1, 3, 25, 25, 28).turned(turned);
        }
        return all;
    }

    private static byte[] picture(double light, long seed, Box... boxes) {
        return picture(MOUNT, light, seed, boxes);
    }

    private static byte[] picture(CameraMount mount, double light, long seed, Box... boxes) {
        Random r = new Random(seed);
        byte[] rgb = new byte[WIDTH * HEIGHT * 3];
        double[] p = new double[3];
        for (int row = 0; row < HEIGHT; row++) {
            for (int col = 0; col < WIDTH; col++) {
                mount.toRobot(1, (WIDTH / 2.0 - col - 0.5) / FOCAL, (HEIGHT / 2.0 - row - 0.5) / FOCAL, p);
                double dx = p[0] - 7, dy = p[1], dz = p[2] - 9;
                double best = dz < 0 ? -9 / dz : 1e9;
                int[] color = dz < 0 ? new int[] {92, 93, 97} : new int[] {200, 205, 210};
                if (dz < 0) {
                    double x = 7 + dx * best;
                    if (x > 30 && x < 31.5) color = new int[] {190, 30, 40}; // a strip of red tape
                    if (Math.hypot(x - 7, dy * best) > 130) color = new int[] {190, 190, 195};
                }
                for (Box b : boxes) {
                    double t0 = 0, t1 = 1e9, c = Math.cos(b.turned), s = Math.sin(b.turned), x = 7 - b.ahead, y = -b.left;
                    double[] from = {x * c + y * s, y * c - x * s, 9}, way = {dx * c + dy * s, dy * c - dx * s, dz};
                    double[] low = {-b.half, -b.half, b.above}, high = {b.half, b.half, b.height};
                    for (int k = 0; k < 3; k++) {
                        double in = (low[k] - from[k]) / way[k], out = (high[k] - from[k]) / way[k];
                        t0 = Math.max(t0, Math.min(in, out));
                        t1 = Math.min(t1, Math.max(in, out));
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

    private static FloorScan scan(CameraMount mount, double light, long seed) {
        FloorScan scan = new FloorScan(WIDTH, HEIGHT, mount, FOCAL);
        scan.learn(picture(mount, light, seed));
        assertTrue(scan.hasLearned());
        return scan;
    }

    private static List<RobotSighting> look(double light, long seed, Box... boxes) {
        return group(scan(MOUNT, light, seed + 1).scan(picture(light, seed, boxes)));
    }

    private static List<RobotSighting> group(List<FloorScan.Edge> edges) {
        List<RobotSighting> out = new ArrayList<>();
        FloorScan.group(0, edges, (t, a, l) -> a > 100, out);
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

    /** There is no floor between them in the picture. One is behind the other, or they stand side by side. */
    @Test
    public void alsoWhenTheyTouchInThePicture() {
        List<RobotSighting> behind = look(1, 5, new Box(44, 8, 8, 14, 30, 30, 30), new Box(62, -4, 8, 14, 30, 30, 30));
        assertEquals(2, behind.size());
        RobotSighting far = behind.get(0), near = behind.get(1);
        assertEquals("the one behind, ahead", 62, far.side.middleAhead, 4);
        assertEquals("the one behind, to the left", -4, far.side.middleLeft, 2);
        assertTrue("it goes on behind the other one", far.onLeft && !far.onRight);
        assertEquals("the one in front, ahead", 44, near.side.middleAhead, 2);
        assertEquals("the one in front, to the left", 8, near.side.middleLeft, 2);

        List<RobotSighting> beside = look(1, 5, new Box(48, 8, 8, 14, 30, 30, 30), new Box(48, -8, 8, 14, 30, 30, 30));
        assertEquals(2, beside.size());
        for (int i = 0; i < 2; i++) assertEquals("to the left", 16 * i - 8, beside.get(i).side.middleLeft, 2);
    }

    /** With a little floor between them, they aren't wider than one robot can be, because the camera only sees a part of each. */
    @Test
    public void alsoWithALittleFloorBetweenThem() {
        List<RobotSighting> seen = look(1, 5, new Box(36, 14.5, 8, 14, 30, 30, 30), new Box(36, -7.5, 8, 14, 30, 30, 30));
        assertEquals(2, seen.size());
        for (int i = 0; i < 2; i++) assertEquals("to the left", 22 * i - 7.5, seen.get(i).side.middleLeft, 2);
        assertTrue("one of them goes on outside of the picture", seen.get(1).onLeft && !seen.get(1).onRight && !seen.get(0).onLeft);
    }

    /** A leg of the HIVE's frame hides a part of a robot that stands behind it. That is still one robot. */
    @Test
    public void aLegOfTheFrameDoesNotCutARobotInTwo() {
        FloorScan scan = scan(MOUNT, 1, 2);
        for (double left = -2; left <= 8; left += 2) {
            Box robot = new Box(56, left, 8, 14, 30, 40, 60), leg = new Box(28, 2, 1, 40, 60, 60, 60);
            List<RobotSighting> seen = new ArrayList<>();
            FloorScan.group(0, scan.scan(picture(1, 7, robot, leg)), (t, a, l) -> Math.hypot(a - leg.ahead, l - leg.left) < 4, seen);
            assertEquals("robots behind the leg, " + left + " in to the left", 1, seen.size());
            assertEquals("to the left", left, seen.get(0).side.middleLeft, 3);
        }
    }

    /** Between the wheels of a robot, the camera sees some of the floor under it. So that ends further away than the robot begins. */
    @Test
    public void goesByTheWheelsOfARobot() {
        FloorScan scan = scan(MOUNT, 1, 2);
        double further = 0, n = 0;
        for (double ahead = 26; ahead <= 56; ahead += 6) {
            for (double turned = 0; turned < 1.5; turned += 0.3) {
                List<RobotSighting> seen = group(scan.scan(picture(1, 3, onWheels(ahead, 2, turned))));
                String at = ahead + " in ahead, turned by " + turned;
                assertEquals(at, 1, seen.size());
                NearSide its = seen.get(0).side;
                assertEquals(at + ", inches off", 0, Math.hypot(its.middleAhead - ahead, its.middleLeft - 2), 5);
                further += its.middleAhead - ahead;
                n++;
            }
        }
        assertEquals("inches too far away on average", 0, further / n, 1);
    }

    /**
     * Upright edges lean outward in the picture of a camera that looks down. So beside a robot, a column first shows floor and then the upper part of
     * the robot, as if that stood far behind it.
     */
    @Test
    public void isNotFooledByTheUpperPartOfARobot() {
        CameraMount down = CameraMount.at(7, 0, 9).pitchUp(-25);
        FloorScan scan = scan(down, 1, 2);
        int fooled = 0;
        for (double ahead = 26; ahead <= 32; ahead += 2) {
            for (double turned = 0; turned < 1.5; turned += 0.3) {
                Box box = new Box(ahead, 5, 8, 17, 30, 30, 30).turned(turned);
                List<FloorScan.Edge> edges = scan.scan(picture(down, 1, 3, box));
                double furthest = 0;
                for (FloorScan.Edge e : edges) furthest = Math.max(furthest, Math.hypot(e.ahead - ahead, e.left - 5));
                if (furthest > 15) fooled++; // its corners are 11.3 in away from its middle
                List<RobotSighting> seen = group(edges);
                String at = ahead + " in ahead, turned by " + turned;
                assertEquals(at, 1, seen.size());
                assertEquals(at, 0, Math.hypot(seen.get(0).side.middleAhead - ahead, seen.get(0).side.middleLeft - 5), 3.5);
            }
        }
        assertTrue("pictures with something far behind the robot: " + fooled, fooled > 12);
    }

    /** What the robot takes for floor that it has seen has to be floor where it would have found somebody. */
    @Test
    public void findsWhomItSaysThatItWouldNotice() {
        FloorScan scan = scan(MOUNT, 1, 2);
        Random random = new Random(1);
        int[] robots = new int[2], found = new int[2];
        for (int i = 0; i < 400; i++) {
            double away = 14 + 50 * random.nextDouble(), direction = Math.toRadians(-60 + 120 * random.nextDouble());
            double ahead = 7 + away * Math.cos(direction), left = away * Math.sin(direction), half = 7 + 2 * random.nextDouble();
            Box box = new Box(ahead, left, half, 8 + 8 * random.nextDouble(), 30, 40, 60).turned(random.nextDouble());
            int says = scan.notices(ahead, left) ? 1 : 0;
            robots[says]++;
            if (!group(scan.scan(picture(1, i, box))).isEmpty()) found[says]++;
        }
        assertTrue("of " + robots[1] + " robots, it found " + found[1], found[1] > 0.97 * robots[1]);
        assertTrue("it also found " + found[0] + " others", found[1] > 5 * found[0]);
    }

    /** The simulator doesn't paint pictures. It works out what would be found in them. */
    @Test
    public void theSimulatorSeesTheSame() {
        CameraMount guess = CameraMount.at(7, 0, 9).pitchUp(-8.7); // the camera is really at MOUNT
        FloorScan scan = scan(guess, 1, 2), real = scan.at(MOUNT);
        Random random = new Random(4);
        for (int i = 0; i < 60; i++) {
            List<double[]> things = new ArrayList<>();
            double[] ahead = new double[2], left = new double[2];
            for (int k = 0; k < 2; k++) {
                ahead[k] = 25 + 35 * random.nextDouble();
                left[k] = (k == 0 ? -1 : 1) * 24 * random.nextDouble();
            }
            Box[] boxes = Arrays.copyOf(onWheels(ahead[0], left[0], random.nextDouble()), 6);
            boxes[5] = new Box(ahead[1], left[1], 8, 14, 30, 40, 60).turned(random.nextDouble());
            for (Box b : boxes) things.add(b.asThing());
            List<FloorScan.Edge> painted = scan.scan(picture(1, i, boxes)), says = scan.scan(things, real);
            FloorScan.Edge[] at = new FloorScan.Edge[WIDTH];
            for (FloorScan.Edge e : painted) at[e.column] = e;
            int same = 0, all = 0;
            for (FloorScan.Edge e : says) {
                if (e.away > 60) continue;
                all++;
                FloorScan.Edge other = at[e.column];
                // The strip of tape in front of a robot can look like a part of it.
                if (other != null && Math.abs(other.away - e.away) < 3 && other.orNearer == e.orNearer && other.side == e.side) same++;
            }
            assertTrue("picture " + i + ": " + same + " columns of " + all + " are the same", same > 0.9 * all);
        }
    }
}
