package io.github.rejatkrishnan.lodestar.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.plan.PaintedWebcam.Box;
import io.github.rejatkrishnan.lodestar.season.Game;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.junit.Test;

/**
 * In most games, balls lie everywhere on the floor. A few of them side by side, with a wall right behind them, are as wide and as tall in the picture
 * as a robot. Their color tells them from one.
 */
public class BallsInThePictureTest {
    private static final CameraMount[] LENSES = {
        CameraMount.at(7, 0, 6).pitchUp(-6), CameraMount.at(7, 0, 9).pitchUp(-8), CameraMount.at(7, 0, 13).pitchUp(-15)
    };
    private static final int[] YELLOW = {225, 180, 40}, RED = {190, 30, 35}, BLUE = {25, 55, 160}, BLACK = {50, 50, 54};

    /** Inches ahead. */
    private static final double WALL = 62;

    private final Traffic traffic = new Traffic(new ArrayList<>(), Game.FIELD_WALL);
    private CameraMount lens = LENSES[1];
    private PaintedWebcam webcam;
    private FloorScan scan;
    private long pictures;

    /** The camera sees an empty floor first, in this light. */
    private void looksAt(double light, double... lamp) {
        webcam = new PaintedWebcam(lens).floor((ahead, left) -> PaintedWebcam.TILES).light(light).lamp(lamp[0], lamp[1], lamp[2]);
        scan = new FloorScan(PaintedWebcam.WIDTH, PaintedWebcam.HEIGHT, lens, PaintedWebcam.FOCAL);
        PaintedWebcam.Picture empty = webcam.takes(++pictures);
        scan.learn(empty.rgb, empty.rough, false);
        assertTrue(scan.hasLearned());
    }

    /** Which robots it sees in front of a wall that it knows. */
    private List<RobotSighting> robots(List<Box> things) {
        List<Box> all = new ArrayList<>(things);
        all.add(new Box(WALL + 1, 0, 1, 12, 35, 35, 38).wide(90));
        PaintedWebcam.Picture p = webcam.takes(++pictures, all.toArray(new Box[0]));
        traffic.here(0, new Pose(Game.FIELD_WALL - WALL, 0, 0));
        List<RobotSighting> seen = new ArrayList<>(), robots = new ArrayList<>();
        FloorScan.group(0, scan.scan(p.rgb, p.rough), traffic.field, seen);
        for (RobotSighting s : seen) if (traffic.field.isRobot(s)) robots.add(s);
        return robots;
    }

    /** Four balls that touch each other. */
    private static List<Box> row(double ahead, double left, int[]... colors) {
        return row(4, ahead, left, colors);
    }

    private static List<Box> row(int balls, double ahead, double left, int[]... colors) {
        List<Box> all = new ArrayList<>();
        for (int i = 0; i < balls; i++) {
            int[] color = colors[i % colors.length];
            all.add(Box.ball(ahead + 0.5 * i, left + 3.3 * i, color == YELLOW ? 2.8 : 3.6, color));
        }
        return all;
    }

    @Test
    public void ballsInFrontOfAWallAreNoRobot() {
        int fooled = 0;
        for (CameraMount each : LENSES) {
            lens = each;
            looksAt(1, 1, 1, 1);
            for (double ahead = 30; ahead < WALL - 5; ahead += 3) {
                String at = "a camera " + lens.up + " in high, balls " + ahead + " in ahead";
                assertEquals(at + ", yellow", 0, robots(row(ahead, -4, YELLOW)).size());
                assertEquals(at + ", red and blue", 0, robots(row(ahead, -9, RED, BLUE)).size());
                assertEquals(at + ", all of them", 0, robots(row(ahead, 3, BLUE, YELLOW, RED)).size());
                fooled += robots(row(ahead, -4, BLACK)).size();
            }
        }
        assertTrue("black ones look like a robot in " + fooled + " of 27 pictures", fooled > 9);
    }

    /** The camera sees hardly any floor between them, so together they look as tall as a robot. */
    @Test
    public void oneBehindTheOther() {
        int fooled = 0;
        for (CameraMount each : LENSES) {
            lens = each;
            looksAt(1, 1, 1, 1);
            double hides = 1.2 * lens.up / (lens.up - 2.8);
            for (double ahead = 26; ahead < 38; ahead += 2) {
                for (int[][] colors : new int[][][] {{YELLOW, RED, BLUE}, {BLUE, RED, YELLOW}, {BLACK, BLACK, BLACK}}) {
                    List<Box> things = new ArrayList<>();
                    double away = ahead - 7;
                    for (int i = 0; i < 3 && 7 + away < WALL; i++, away *= hides) things.addAll(row(7 + away, -5, colors[i]));
                    int seen = robots(things).size();
                    if (colors[0] == BLACK) fooled += seen;
                    else assertEquals("a camera " + lens.up + " in high, the first ones " + ahead + " in ahead, first red " + colors[0][0], 0, seen);
                }
            }
        }
        assertTrue("black ones look like a robot in " + fooled + " of 18 pictures", fooled > 9);
    }

    @Test
    public void inAnyLight() {
        for (double[] lamp : new double[][] {{1, 1, 1}, {1.15, 1, 0.55}, {0.85, 1, 1.2}}) {
            for (double light : new double[] {0.35, 0.7, 1.3}) {
                looksAt(light, lamp);
                for (double ahead = 38; ahead < WALL - 5; ahead += 4) {
                    String at = "balls " + ahead + " in ahead, light " + light + ", blue " + lamp[2];
                    assertEquals(at, 0, robots(row(ahead, -5, YELLOW, RED, YELLOW, BLUE)).size());
                }
            }
        }
    }

    /** Balls hide the lower part of a robot, and its upper part alone looks further away, or like the wall behind it. */
    @Test
    public void aRobotBehindThemIsStillOneRobot() {
        looksAt(1, 1, 1, 1);
        for (double ahead = 36; ahead <= 54; ahead += 2) {
            for (int balls = 1; balls <= 3; balls++) {
                List<Box> things = row(balls, ahead - 13, -5, YELLOW, BLUE);
                things.add(new Box(ahead, 0, 8, 13, 60, 60, 64).real());
                List<RobotSighting> seen = robots(things);
                String at = "a robot " + ahead + " in ahead, behind " + balls + " balls";
                assertEquals(at, 1, seen.size());
                assertEquals(at, ahead, seen.get(0).side.middleAhead, 2.5);
                assertEquals(at, 0, seen.get(0).side.middleLeft, 2);
            }
        }
    }

    /** Its lower part is as low and as colorful as balls, but too wide for them. So it doesn't get lost in front of another robot. */
    @Test
    public void aRobotWithAColorfulBumperIsNoBall() {
        looksAt(1, 1, 1, 1);
        for (double ahead = 30; ahead <= 38; ahead += 2) {
            Box bumper = new Box(ahead, 5, 8.2, 3, BLUE), robot = new Box(ahead, 5, 8, 13, 30, 30, 33);
            List<RobotSighting> seen = robots(Arrays.asList(bumper, robot, new Box(ahead + 14, -10, 8, 13, 30, 30, 33)));
            assertEquals("robots, the first one " + ahead + " in ahead", 2, seen.size());
            assertEquals("ahead", ahead, seen.get(1).side.middleAhead, 2.5);
            assertEquals("to the left", 5, seen.get(1).side.middleLeft, 2.5);
        }
    }

    /** Many robots have plates in the color of their team. */
    @Test
    public void aColorfulRobotIsNoBall() {
        looksAt(1, 1, 1, 1);
        for (int[] color : new int[][] {YELLOW, RED, BLUE}) {
            for (double ahead = 32; ahead <= 50; ahead += 3) {
                for (boolean isReal : new boolean[] {false, true}) {
                    Box robot = new Box(ahead, 2, 8, 11, color);
                    List<Box> things = new ArrayList<>();
                    things.add(isReal ? robot.real() : robot);
                    List<RobotSighting> seen = robots(things);
                    String at = "robot " + ahead + " in ahead, its red is " + color[0];
                    assertEquals(at, 1, seen.size());
                    assertEquals(at, ahead, seen.get(0).side.middleAhead, 3);
                }
            }
        }
    }

    /** The simulator doesn't paint pictures. It works out what would be found in them. */
    @Test
    public void theSimulatorSeesTheSameBalls() {
        looksAt(1, 1, 1, 1);
        int same = 0, all = 0;
        for (double ahead = 25; ahead <= 55; ahead += 2) {
            List<Box> boxes = row(ahead, -7, YELLOW, RED, BLUE);
            boxes.add(new Box(WALL + 1, 0, 1, 12, 35, 35, 38).wide(90));
            List<Solid> things = new ArrayList<>();
            for (Box b : boxes) things.add(b.asSolid());
            PaintedWebcam.Picture p = webcam.takes(++pictures, boxes.toArray(new Box[0]));
            FloorScan.Edge[] at = new FloorScan.Edge[PaintedWebcam.WIDTH];
            for (FloorScan.Edge e : scan.scan(p.rgb, p.rough)) if (!e.isLow) at[e.column] = e;
            for (FloorScan.Edge e : scan.scan(things, Pose.ZERO, scan)) {
                if (e.isLow) continue;
                all++;
                FloorScan.Edge other = at[e.column];
                if (other != null && other.isBall == e.isBall && Math.abs(other.away - e.away) < 3) same++;
            }
        }
        assertTrue(same + " columns of " + all + " are the same", same > 0.95 * all);
    }
}
