package io.github.rejatkrishnan.lodestar.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.plan.PaintedWebcam.Box;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import java.util.Arrays;
import java.util.List;
import java.util.Random;
import org.junit.Test;

/** Where balls lie, as one picture shows it. The robot stands in the middle of the field and faces ahead. */
public class BallScanTest {
    private static final List<BallKind> KINDS = new Biobuzz().balls();
    private static final CameraMount LENS = CameraMount.at(7, 0, 9).pitchUp(-10);

    private final Random random = new Random(3);

    /** A ball so many inches from the lens, somewhere in the picture. */
    private Solid ball(BallKind kind, double away) {
        double way = 0.7 * (random.nextDouble() - 0.5);
        return Solid.ball(LENS.forward + away * Math.cos(way), away * Math.sin(way), kind);
    }

    /** A ball like that one, so many inches to the left of it. */
    private static Solid beside(Solid ball, double inches) {
        return beside(ball, 0, inches);
    }

    /** A ball like that one, so many inches behind it, as seen from the lens, and so many to the left. */
    private static Solid beside(Solid ball, double behind, double left) {
        double ahead = ball.x - LENS.forward, away = Math.hypot(ahead, ball.y), c = ahead / away, s = ball.y / away;
        return Solid.ball(ball.x + behind * c - left * s, ball.y + behind * s + left * c, ball.kind);
    }

    /** What it finds if each pixel has just the color of what it shows. */
    private static List<BallSighting> finds(Solid... balls) {
        FloorScan view = new FloorScan(160, 122, LENS, 160);
        FloorScan.Scene picture = view.picture(Arrays.asList(balls), Pose.ZERO);
        int[] colors = picture.balls(KINDS);
        return new BallScan(view, KINDS).find(0, i -> colors[i], view.scan(picture)).balls;
    }

    /**
     * It has found one of these. So many inches from the lens, a picture may be off by so many inches along the line of sight, and to the side.
     * Further away it is more, because then a pixel is more of the floor.
     */
    private static void isAt(BallSighting it, double most, double side, Solid... balls) {
        double off = Double.MAX_VALUE, along = 0, across = 0, away = 0;
        for (Solid ball : balls) {
            double dx = it.ahead - ball.x, dy = it.left - ball.y;
            if (Math.hypot(dx, dy) > off) continue;
            off = Math.hypot(dx, dy);
            double ahead = ball.x - LENS.forward;
            away = Math.hypot(ahead, ball.y);
            along = (dx * ahead + dy * ball.y) / away;
            across = (dy * ahead - dx * ball.y) / away;
            assertEquals(ball.kind, it.kind);
        }
        String text = it.kind.name + ", " + away + " in away";
        assertEquals(text, 0, along, most * (1 + 0.001 * away * away));
        assertEquals(text + ", to the side", 0, across, side);
    }

    /** Beyond 60 inches, one pixel is 4 inches of the floor or more. */
    @Test
    public void findsTheMiddleOfABallBetweenThePixels() {
        for (BallKind kind : KINDS) {
            for (double away = 15; away < 74; away += 0.25) {
                Solid ball = ball(kind, away);
                List<BallSighting> seen = finds(ball);
                assertEquals(kind.name + ", " + away + " in away", 1, seen.size());
                isAt(seen.get(0), 0.3, 0.12, ball);
            }
        }
    }

    /** Then each of them has the color of the other one right beside it. */
    @Test
    public void ofTwoThatTouchItFindsBoth() {
        for (BallKind kind : KINDS) {
            for (double away = 25; away < 70; away += 0.25) {
                Solid ball = ball(kind, away), other = beside(ball, kind.thick + 0.5 * (away % 1));
                List<BallSighting> seen = finds(ball, other);
                assertEquals(kind.name + ", " + away + " in away", 2, seen.size());
                for (BallSighting it : seen) isAt(it, 0.3, 0.4, ball, other);
                assertTrue(Math.hypot(seen.get(0).ahead - seen.get(1).ahead, seen.get(0).left - seen.get(1).left) > kind.thick / 2);
            }
        }
    }

    /** The one in front hides a part of the other one. */
    @Test
    public void ofTwoBehindOneAnotherItFindsBoth() {
        for (BallKind kind : KINDS) {
            for (double away = 20; away < 34; away += 0.25) {
                Solid ball = ball(kind, away);
                Solid other = beside(ball, (1 + 0.8 * (away % 1)) * kind.thick, (ball.y > 0 ? -0.5 : 0.5) * kind.thick); // not over the edge
                List<BallSighting> seen = finds(ball, other);
                assertEquals(kind.name + ", " + away + " in away", 2, seen.size());
                for (BallSighting it : seen) isAt(it, 0.7, 0.4, ball, other);
            }
        }
    }

    /** With holes, shadows and noise, as in the picture of a real webcam. */
    @Test
    public void findsThemInAPaintedPicture() {
        PaintedWebcam webcam = new PaintedWebcam(LENS).floor((ahead, left) -> PaintedWebcam.TILES).light(1);
        FloorScan view = new FloorScan(PaintedWebcam.WIDTH, PaintedWebcam.HEIGHT, LENS, PaintedWebcam.FOCAL);
        long pictures = 0;
        PaintedWebcam.Picture empty = webcam.takes(++pictures);
        view.learn(empty.rgb, empty.rough, false);
        for (BallKind kind : KINDS) {
            double sum = 0;
            int n = 0;
            for (double away = 15; away < 64; away += 1) {
                Solid ball = ball(kind, away);
                PaintedWebcam.Picture p = webcam.takes(
                        ++pictures, Box.ball(ball.x, ball.y, kind.thick, kind.color >> 16, kind.color >> 8 & 255, kind.color & 255));
                List<BallSighting> seen = new BallScan(view, KINDS).find(0, p.rgb, view.scan(p.rgb, p.rough)).balls;
                assertEquals(kind.name + ", " + away + " in away", 1, seen.size());
                isAt(seen.get(0), 0.4, 0.2, ball);
                n++;
                sum += Math.pow(Math.hypot(seen.get(0).ahead - ball.x, seen.get(0).left - ball.y), 2);
            }
            assertEquals(kind.name + ", on average", 0, Math.sqrt(sum / n), 0.45);
        }
    }
}
