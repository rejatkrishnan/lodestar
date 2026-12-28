package io.github.rejatkrishnan.lodestar.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.plan.PaintedWebcam.Box;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Random;
import org.junit.Test;

/** Paints pictures of a floor with things on it, and checks what is found in them. */
public class FloorScanTest {
    static final CameraMount MOUNT = CameraMount.at(7, 0, 9).pitchUp(-8);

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

    private static PaintedWebcam.Picture picture(CameraMount mount, double light, long seed, Box... boxes) {
        return new PaintedWebcam(mount).light(light).takes(seed, boxes);
    }

    private static PaintedWebcam withoutTape(CameraMount mount) {
        return new PaintedWebcam(mount).floor((ahead, left) -> PaintedWebcam.TILES);
    }

    private static List<FloorScan.Edge> find(FloorScan scan, PaintedWebcam.Picture picture) {
        return scan.scan(picture.rgb, picture.rough);
    }

    private static FloorScan scan(CameraMount mount, double light, long seed) {
        FloorScan scan = new FloorScan(PaintedWebcam.WIDTH, PaintedWebcam.HEIGHT, mount, PaintedWebcam.FOCAL);
        PaintedWebcam.Picture empty = picture(mount, light, seed);
        scan.learn(empty.rgb, empty.rough, false);
        assertTrue(scan.hasLearned());
        return scan;
    }

    private static List<RobotSighting> look(double light, long seed, Box... boxes) {
        return group(find(scan(MOUNT, light, seed + 1), picture(MOUNT, light, seed, boxes)));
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

    /** The balls of BIOBUZZ lie everywhere, and some of them hide a part of a robot that stands further back. That is still one robot. */
    @Test
    public void aBallInFrontOfARobotDoesNotCutItInTwo() {
        Box ball = new Box(28, 0, 1.8, 3.6, 230, 190, 30);
        for (double ahead = 46; ahead <= 60; ahead += 2) {
            List<RobotSighting> seen = look(1, 5, ball, new Box(ahead, 2, 8, 13, 30, 40, 60));
            assertEquals("robots, " + ahead + " in ahead", 1, seen.size());
            assertEquals("ahead", ahead, seen.get(0).side.middleAhead, 2.5);
            assertEquals("to the left", 2, seen.get(0).side.middleLeft, 1.5);
        }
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
            FloorScan.group(0, find(scan, picture(MOUNT, 1, 7, robot, leg)), (t, a, l) -> Math.hypot(a - leg.ahead, l - leg.left) < 4, seen);
            assertEquals("robots behind the leg, " + left + " in to the left", 1, seen.size());
            assertEquals("to the left", left, seen.get(0).side.middleLeft, 3);
        }
    }

    /** Of the floor between a bar of the HIVE's frame and a robot behind it, the camera only sees a thin strip. */
    @Test
    public void seesARobotBehindABarOfTheFrame() {
        FloorScan scan = scan(MOUNT, 1, 2);
        Box bar = new Box(38, 0, 1, 2.2, 190, 190, 195).wide(40);
        for (double ahead = 59; ahead <= 67; ahead++) {
            List<RobotSighting> seen = new ArrayList<>();
            List<FloorScan.Edge> edges = find(scan, withoutTape(MOUNT).takes(7, bar, new Box(ahead, 3, 8, 14, 30, 40, 60)));
            FloorScan.group(0, edges, (t, a, l) -> Math.abs(a - bar.ahead) < 3, seen);
            assertEquals("robots, " + ahead + " in ahead", 1, seen.size());
            assertEquals("ahead", ahead, seen.get(0).side.middleAhead, 3);
        }
    }

    /** With balls behind it, a bar looks as tall as a robot. */
    @Test
    public void ballsBehindABarOfTheFrameAreNoRobot() {
        FloorScan scan = scan(MOUNT, 1, 2);
        Box bar = new Box(30, 0, 1, 2.2, 190, 190, 195).wide(40);
        int[] red = {190, 30, 35}, black = {40, 40, 43};
        int fooled = 0;
        for (double ahead = 36; ahead <= 50; ahead++) {
            for (int[] color : new int[][] {red, black}) {
                List<RobotSighting> seen = new ArrayList<>();
                PaintedWebcam.Picture p = withoutTape(MOUNT).takes(7, bar, Box.ball(ahead, 0, 3.6, color), Box.ball(ahead, 3.6, 3.6, color));
                FloorScan.group(0, find(scan, p), (t, a, l) -> Math.abs(a - bar.ahead) < 3, seen);
                if (color == black) fooled += seen.size();
                else assertEquals("robots, balls " + ahead + " in ahead", 0, seen.size());
            }
        }
        assertTrue("black ones look like a robot in " + fooled + " of 15 pictures", fooled > 2);
    }

    /** Between the wheels of a robot, the camera sees some of the floor under it. So that ends further away than the robot begins. */
    @Test
    public void goesByTheWheelsOfARobot() {
        FloorScan scan = scan(MOUNT, 1, 2);
        double further = 0, n = 0;
        for (double ahead = 26; ahead <= 56; ahead += 6) {
            for (double turned = 0; turned < 1.5; turned += 0.3) {
                List<RobotSighting> seen = group(find(scan, picture(MOUNT, 1, 3, onWheels(ahead, 2, turned))));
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
        PaintedWebcam webcam = withoutTape(down);
        int fooled = 0;
        for (double ahead = 26; ahead <= 32; ahead += 2) {
            for (double turned = 0; turned < 1.5; turned += 0.3) {
                Box box = new Box(ahead, 5, 8, 17, 30, 30, 30).turned(turned);
                List<FloorScan.Edge> edges = find(scan, webcam.takes(3, box));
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
            if (!group(find(scan, picture(MOUNT, 1, i, box))).isEmpty()) found[says]++;
        }
        assertTrue("of " + robots[1] + " robots, it found " + found[1], found[1] > 0.97 * robots[1]);
        assertTrue("it also found " + found[0] + " others", found[1] > 5 * found[0]);
    }

    /** The simulator doesn't paint pictures. It works out what would be found in them. */
    @Test
    public void theSimulatorSeesTheSame() {
        CameraMount guess = CameraMount.at(7, 0, 9).pitchUp(-8.7); // the camera is really at MOUNT
        FloorScan scan = scan(guess, 1, 2), real = scan.at(MOUNT);
        PaintedWebcam webcam = withoutTape(MOUNT);
        Random random = new Random(4);
        for (int i = 0; i < 60; i++) {
            List<Solid> things = new ArrayList<>();
            double[] ahead = new double[2], left = new double[2];
            for (int k = 0; k < 2; k++) {
                ahead[k] = 25 + 35 * random.nextDouble();
                left[k] = (k == 0 ? -1 : 1) * 24 * random.nextDouble();
            }
            Box[] boxes = Arrays.copyOf(onWheels(ahead[0], left[0], random.nextDouble()), 6);
            boxes[5] = new Box(ahead[1], left[1], 8, 14, 30, 40, 60).turned(random.nextDouble());
            for (Box b : boxes) things.add(b.asSolid());
            List<FloorScan.Edge> painted = find(scan, webcam.takes(i, boxes)), says = scan.scan(things, Pose.ZERO, real);
            FloorScan.Edge[] at = new FloorScan.Edge[PaintedWebcam.WIDTH];
            for (FloorScan.Edge e : painted) if (!e.isLow) at[e.column] = e;
            int same = 0, all = 0;
            for (FloorScan.Edge e : says) {
                if (e.isLow || e.away > 60) continue;
                all++;
                FloorScan.Edge other = at[e.column];
                if (other == null || Math.abs(other.away - e.away) > 3 || other.side != e.side) continue;
                // The lowest row of the picture may show a bit of both.
                if (other.orNearer == e.orNearer || e.away < scan.nearest() + 1) same++;
            }
            assertTrue("picture " + i + ": " + same + " columns of " + all + " are the same", same > 0.9 * all);
        }
    }
}
