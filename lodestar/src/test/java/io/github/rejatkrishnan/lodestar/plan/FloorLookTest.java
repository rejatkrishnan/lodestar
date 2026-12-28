package io.github.rejatkrishnan.lodestar.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.plan.PaintedWebcam.Box;
import io.github.rejatkrishnan.lodestar.plan.PaintedWebcam.Floor;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import org.junit.Test;

/** The floor is gray, and so are many robots. In these pictures, everything looks as it does in photos of real fields. */
public class FloorLookTest {
    private static final CameraMount LOW = CameraMount.at(7, 0, 9).pitchUp(-8), HIGH = CameraMount.at(7, 0, 24).pitchUp(-35);
    private static final int[] TILES = PaintedWebcam.TILES;
    private static final Floor PLAIN = (ahead, left) -> TILES;

    private PaintedWebcam webcam = new PaintedWebcam(LOW).floor(PLAIN);
    private FloorScan scan = scanner(LOW);
    private long pictures;

    private static FloorScan scanner(CameraMount lens) {
        return new FloorScan(PaintedWebcam.WIDTH, PaintedWebcam.HEIGHT, lens, PaintedWebcam.FOCAL);
    }

    /** The robot sees this before START, or while it drives. */
    private void learns(boolean started, Box... boxes) {
        PaintedWebcam.Picture p = webcam.takes(++pictures, boxes);
        scan.learn(p.rgb, p.rough, started);
    }

    private List<FloorScan.Edge> finds(Box... boxes) {
        PaintedWebcam.Picture p = webcam.takes(++pictures, boxes);
        return scan.scan(p.rgb, p.rough);
    }

    private List<RobotSighting> robots(Box... boxes) {
        List<RobotSighting> out = new ArrayList<>();
        FloorScan.group(0, finds(boxes), (t, ahead, left) -> false, out);
        return out;
    }

    /** What stands in the picture and is no ball. */
    private int tall(Box... boxes) {
        int n = 0;
        for (FloorScan.Edge e : finds(boxes)) if (!e.isLow) n++;
        return n;
    }

    /** Puts a robot in many places, and says how many of 100 it finds: once, and not more than 4 inches off. */
    private double findsOf100(int robots, int... color) {
        Random random = new Random(3);
        double found = 0;
        for (int i = 0; i < robots; i++) {
            double ahead = 30 + 32 * random.nextDouble(), left = -14 + 28 * random.nextDouble();
            List<RobotSighting> seen = robots(new Box(ahead, left, 8, 9 + 7 * random.nextDouble(), color).turned(1.5 * random.nextDouble()).real());
            if (seen.size() != 1) continue;
            NearSide its = seen.get(0).side;
            if (Math.hypot(its.middleAhead - ahead, its.middleLeft - left) < 4) found++;
        }
        return 100 * found / robots;
    }

    @Test
    public void findsRobotsThatAreAsGrayAsTheFloor() {
        learns(false);
        double found = findsOf100(60, TILES);
        assertTrue("finds " + found + " of 100", found > 90);
        webcam.light(0.4);
        scan = scanner(LOW);
        learns(false);
        found = findsOf100(60, TILES);
        assertTrue("in a dark hall, it finds " + found + " of 100", found > 85);
        for (int i = 0; i < 20; i++) assertEquals("on the empty floor of a dark hall", 0, robots().size());
    }

    /** Tiles have dark seams that look like the teeth of a zipper. Teams put bits of white tape on them, and there are colored lines. */
    @Test
    public void seamsAndTapeAreFloor() {
        learns(false);
        Random random = new Random(1);
        int columns = 0;
        for (int i = 0; i < 80; i++) {
            // Every fourth time, one of the seams runs straight away from the camera.
            double turned = i % 4 == 0 ? 0 : 1.57 * random.nextDouble(), x = 24 * random.nextDouble(), y = i % 4 == 0 ? 6 * random.nextDouble() - 3 : x;
            double c = Math.cos(turned), s = Math.sin(turned);
            int[] line = {0x282828, 0xe6e6e1, 0xc81e28}, color = {line[i % 3] >> 16, line[i % 3] >> 8 & 255, line[i % 3] & 255};
            webcam.floor((ahead, left) -> {
                double along = x + ahead * c - left * s, across = y + ahead * s + left * c;
                double toSeam = Math.min(toLine(along, across), toLine(across, along));
                if (toSeam < 0.12) return new int[] {45, 45, 48};
                return Math.abs(across - 31) < 0.7 ? color : TILES;
            });
            assertEquals("picture " + i, 0, robots().size());
            columns += tall();
        }
        assertTrue("columns with something tall in 80 pictures: " + columns, columns < 160);
    }

    /** How far a place is from the next seam that goes along here, which is a dashed line. */
    private static double toLine(double along, double across) {
        double off = Math.abs(across / 23.5 - Math.round(across / 23.5)) * 23.5;
        return along - 1.7 * Math.floor(along / 1.7) < 1 ? off : 1;
    }

    /** In a room with yellow lamps and some daylight, the shadow of a robot has another color than the rest of the floor. */
    @Test
    public void theShadowOfARobotIsFloor() {
        double[] lamps = {1.1, 1, 0.7};
        webcam = new PaintedWebcam(HIGH);
        scan = scanner(HIGH);
        webcam.floor((ahead, left) -> {
            double beside = Math.max(Math.abs(ahead - 46) - 8, Math.abs(left + 7) - 11), lit = Math.max(0, Math.min(1, beside / 5));
            int[] color = new int[3];
            for (int k = 0; k < 3; k++) color[k] = (int) (TILES[k] * (0.6 + lit * (lamps[k] - 0.6)));
            return color;
        });
        learns(false);
        for (int i = 0; i < 10; i++) {
            List<RobotSighting> seen = robots(new Box(46, 0, 8, 12, 150, 30, 30).real());
            assertEquals(1, seen.size());
            assertEquals("ahead", 46, seen.get(0).side.middleAhead, 2);
            assertEquals("to the left", 0, seen.get(0).side.middleLeft, 2);
            assertEquals("wide", 16, seen.get(0).width, 2);
        }
    }

    /** Under some lamps, gray tiles look brown. */
    @Test
    public void learnsTheColorOfTheLight() {
        webcam.lamp(1.15, 1, 0.55);
        learns(false);
        assertTrue(scan.hasLearned());
        assertEquals("columns with something tall", 0, tall(), 3);
        double found = findsOf100(30, 200, 40, 40);
        assertTrue("finds " + found + " of 100", found > 90);
    }

    /** Not every team has tiles to practice on. */
    @Test
    public void aCarpetIsAFloorToo() {
        webcam.floor((ahead, left) -> {
            Random random = new Random((long) Math.floor(ahead * 5) * 7919 + (long) Math.floor(left * 5));
            random.nextInt();
            int gray = 75 + random.nextInt(50);
            return new int[] {gray, gray, gray + 8};
        });
        learns(false);
        for (int i = 0; i < 5; i++) assertEquals("columns with something tall", 0, tall(), 3);
        double found = findsOf100(30, 200, 40, 40);
        assertTrue("finds " + found + " of 100", found > 90);
    }

    /** What stands right in front of the robot at INIT isn't the floor. */
    @Test
    public void doesNotLearnFromWhatIsNoFloor() {
        learns(false, new Box(19, 0, 8, 14, TILES).real());
        assertFalse("a gray robot", scan.hasLearned());
        webcam.floor((ahead, left) -> new int[] {170, 40, 40});
        learns(false);
        assertFalse("a red carpet", scan.hasLearned());
        // Something gray and smooth stands on a dark floor, so far away that the camera sees as much of one as of the other.
        webcam.light(0.4).floor((ahead, left) -> ahead < 30 ? TILES : new int[] {190, 190, 195});
        learns(false);
        assertTrue(scan.hasLearned());
        assertTrue("it goes by the nearer one", tall() > 150);
        webcam.floor(PLAIN);
        assertEquals("columns with something tall", 0, tall(), 3);
    }

    /** Many cameras see a bit of the intake of their own robot. */
    @Test
    public void aBitOfTheRobotItselfDoesNotBotherIt() {
        Box intake = new Box(14, 0, 2, 5.5, 60, 160, 60).wide(9).real();
        learns(false, intake);
        assertTrue(scan.hasLearned());
        for (int i = 0; i < 10; i++) {
            assertEquals("robots on an empty floor", 0, robots(intake).size());
            List<RobotSighting> seen = robots(intake, new Box(44, 3, 8, 12, TILES).real());
            assertEquals(1, seen.size());
            assertEquals("ahead", 44, seen.get(0).side.middleAhead, 3);
        }
    }

    /** If there is something 20 inches in front of the robot, it learns from the floor before that. */
    @Test
    public void halfOfTheFloorIsEnough() {
        webcam.light(0.4);
        learns(false, new Box(38, 0, 12, 14, 160, 40, 30).wide(30).real());
        assertTrue(scan.hasLearned());
        assertEquals("columns with something tall", 0, tall(), 3);
    }

    /** Clouds, and lamps that somebody dims. */
    @Test
    public void goesWithTheLightDuringTheMatch() {
        learns(false);
        for (int i = 0; i <= 100; i++) {
            webcam.light(1 - 0.006 * i).lamp(1 + 0.0015 * i, 1, 1 - 0.0045 * i);
            learns(true);
            if (i % 10 == 0) assertEquals("columns with something tall after picture " + i, 0, tall(), 3);
        }
        assertEquals(1, robots(new Box(45, 0, 8, 12, 150, 30, 30).real()).size());
        // Then somebody switches off most of the lamps.
        webcam.light(0.18);
        assertTrue("it doesn't know this floor", tall() > 100);
        for (int i = 0; i < 45; i++) learns(true);
        assertEquals("columns with something tall", 0, tall(), 3);
    }

    /** As long as it sees any of the floor, it doesn't take anything else for it, no matter how long that stands there. */
    @Test
    public void doesNotLearnFromAPlateInFrontOfIt() {
        Box plate = new Box(38, 0, 12, 14, 200, 200, 205).wide(30);
        learns(false);
        for (int i = 0; i < 60; i++) learns(true, plate);
        assertTrue("columns with the plate", tall(plate) > 140);
        assertEquals("columns with something tall", 0, tall(), 3);
    }

    /** Right at a clear wall, the camera only sees the room behind it for a while, which may have a floor of its own. */
    @Test
    public void knowsItsFloorAgainAfterItHasSeenAnotherOne() {
        learns(false);
        webcam.floor((ahead, left) -> new int[] {200, 175, 140});
        for (int i = 0; i < 45; i++) learns(true);
        assertEquals("columns with something tall in the other room", 0, tall(), 3);
        webcam.floor(PLAIN);
        assertTrue(tall() > 100);
        learns(true);
        assertEquals("columns with something tall", 0, tall(), 3);
        assertEquals(1, robots(new Box(45, 0, 8, 12, 150, 30, 30).real()).size());
    }

    /** A high camera sees the far side of a ball right in front of it, too. So the ball looks tall. */
    @Test
    public void aBallInFrontOfAHighCameraIsNoRobot() {
        webcam = new PaintedWebcam(HIGH).floor(PLAIN);
        scan = scanner(HIGH);
        learns(false);
        for (double ahead = 24; ahead < 60; ahead += 1.5) {
            assertEquals("columns of a ball " + ahead + " in ahead", 0, tall(new Box(ahead, 2, 1.8, 3.6, 230, 190, 30)));
            assertTrue("columns of a low robot there", tall(new Box(ahead, 2, 1.8, 8, 230, 190, 30)) > 5);
        }
    }

    /** Between the parts of a robot, one sees the floor behind it. */
    @Test
    public void seesOneRobotThroughItsHoles() {
        learns(false);
        for (double ahead = 32; ahead <= 56; ahead += 4) {
            Box beam = new Box(ahead, 0, 8, 2.4, 190, 190, 200), above = new Box(ahead, 0, 8, 12, 30, 30, 35).above(3.2);
            List<RobotSighting> seen = robots(beam, above);
            assertEquals(ahead + " in ahead", 1, seen.size());
            assertEquals(ahead, seen.get(0).side.middleAhead, 1.5);
        }
        // But a ball in front of a robot isn't a part of it.
        List<RobotSighting> seen = robots(new Box(28, 0, 1.8, 3.6, 230, 190, 30), new Box(56, 0, 8, 12, 30, 30, 35));
        assertEquals(1, seen.size());
        assertEquals(56, seen.get(0).side.middleAhead, 1.5);
    }

    /** The walls of a field are clear. Behind them, one sees the floor of the room. Only the rail at the bottom stands out. */
    @Test
    public void theRailOfAClearWallIsLow() {
        learns(false);
        for (double ahead = 35; ahead <= 75; ahead += 8) {
            Box rail = new Box(ahead, 0, 0.5, 2, 25, 25, 25).wide(80);
            int columns = 0;
            for (FloorScan.Edge e : finds(rail)) {
                assertTrue("it isn't tall", e.isLow);
                assertEquals(ahead - 0.5, e.ahead, 0.05 * ahead);
                columns++;
            }
            assertTrue(columns + " columns show it", columns > 140);
            assertEquals(0, robots(rail).size());
        }
    }
}
