package io.github.rejatkrishnan.lodestar.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.plan.PaintedWebcam.Box;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import org.junit.Test;

/** What a webcam that sees the floor does, from its first picture on. */
public class FloorWatcherTest {
    private static final CameraMount SAID = FloorScanTest.MOUNT;
    private static final int WIDTH = PaintedWebcam.WIDTH, HEIGHT = PaintedWebcam.HEIGHT;
    private static final double FOCAL = PaintedWebcam.FOCAL;

    private CameraMount mount = SAID;
    private final CameraTilt tilt = new CameraTilt(SAID);
    private final FloorWatcher watcher = new FloorWatcher(tilt, () -> mount);
    private final Biobuzz game = new Biobuzz();
    private final Traffic traffic = new Traffic(game.obstacles(14), game.solids(), 70.67);
    private final RobotWatcher.Field empty = (time, ahead, left) -> ahead > 100;
    private double time;

    private static PaintedWebcam.Picture picture(double light, long seed, Box... boxes) {
        return new PaintedWebcam(SAID).light(light).takes(seed, boxes);
    }

    /** How many robots it finds in a picture. */
    private int robotsIn(PaintedWebcam.Picture picture) {
        watcher.next();
        watcher.take(time, picture.rgb, picture.rough);
        time += 0.05;
        List<RobotSighting> out = new ArrayList<>();
        assertTrue("there is something new", watcher.collect(out, empty));
        assertFalse("each picture only counts once", watcher.collect(out, empty));
        return out.size();
    }

    @Test
    public void learnsWhatTheFloorLooksLikeBeforeStart() {
        assertFalse("the camera isn't up yet", watcher.sees() || watcher.canSee(40, 0) || watcher.notices(40, 0));
        assertFalse(watcher.collect(new ArrayList<>(), empty));
        watcher.begin(WIDTH, HEIGHT, FOCAL);
        assertTrue(watcher.sees() && watcher.canSee(40, 0) && watcher.notices(40, 0));
        // This hall is so dark that nobody would take these tiles for tiles.
        double dark = 0.45;
        for (int i = 0; i < 3; i++) assertEquals(0, robotsIn(picture(dark, i)));
        watcher.matchStarted();
        Box ahead = new Box(45, 4, 8, 14, 200, 30, 30), close = new Box(24, 0, 8, 14, 210, 210, 215);
        assertEquals(1, robotsIn(picture(dark, 5, ahead)));
        // From now on, a gray robot may be right in front of it. It must not take that for the floor.
        for (int i = 0; i < 20; i++) assertEquals(1, robotsIn(picture(dark, i, close)));
        assertEquals(0, robotsIn(picture(dark, 6)));
    }

    /** Some webcams need seconds until their first picture. Then the match has already begun. */
    @Test
    public void aCameraThatComesUpLateLearnsItThen() {
        watcher.matchStarted();
        watcher.begin(WIDTH, HEIGHT, FOCAL);
        double dark = 0.45;
        assertEquals(0, robotsIn(picture(dark, 1)));
        assertEquals(1, robotsIn(picture(dark, 2, new Box(45, 4, 8, 14, 200, 30, 30))));
    }

    /** One that is tilted up, for the AprilTags, has nothing to do here. */
    @Test
    public void aCameraThatSeesNoFloorLeavesItAlone() {
        mount = CameraMount.at(7, 0, 9).pitchUp(35);
        watcher.begin(WIDTH, HEIGHT, FOCAL);
        assertFalse(watcher.sees());
        assertNull(watcher.next());
    }

    /** It takes pictures from all over an empty field with a camera that points a little lower than the team has said. */
    private void drives(int pictures, CameraMount real, boolean isLost) {
        List<Solid> field = new ArrayList<>(game.solids());
        for (int side = -1; side <= 1; side += 2) {
            field.add(Solid.box("wall", side * 71.67, 0, 2, 145).between(0, 12));
            field.add(Solid.box("wall", 0, side * 71.67, 145, 2).between(0, 12));
        }
        for (int i = 0; i < pictures; i++) {
            Pose here = Pose.of(45 * Math.cos(i), (i % 2 == 0 ? 45 : -45) + 8 * Math.sin(3 * i), 77 * i);
            watcher.next();
            watcher.take(time, field, here, new FloorScan(WIDTH, HEIGHT, real, FOCAL));
            traffic.look(Collections.singletonList(watcher), time, here, isLost);
            time += 0.05;
        }
    }

    @Test
    public void findsOutTheTiltWhileTheRobotDrives() {
        watcher.begin(WIDTH, HEIGHT, FOCAL);
        CameraMount real = SAID.pitchUp(-12);
        // Somebody may still carry the robot around, or put it down somewhere else.
        drives(60, real, false);
        assertFalse("it learns nothing before START", tilt.isKnown());
        watcher.matchStarted();
        drives(60, real, true);
        assertFalse("it learns nothing as long as nobody has said where it is", tilt.isKnown());
        drives(60, real, false);
        assertTrue(tilt.isKnown());
        assertEquals(-12, tilt.of(SAID).pitch, 0.5);
        assertEquals("it looks at the next picture like that", -12, watcher.next().mount.pitch, 0.7);
        assertEquals("The camera is set up as pitchUp(-8), but the walls say pitchUp(-12). Change it in Robot.java.", watcher.problem());
        assertTrue("robots on an empty field: " + traffic.others(), traffic.others().isEmpty());
    }

    /** AprilTags may show better how it sits. The next picture goes by that. */
    @Test
    public void goesByWhatTheTagsSay() {
        watcher.begin(WIDTH, HEIGHT, FOCAL);
        mount = CameraMount.at(9, 1, 9).pitchUp(-10);
        assertEquals(-10, watcher.next().mount.pitch, 1e-9);
        assertEquals(9, watcher.next().mount.forward, 1e-9);
    }

    /** As long as nobody knows where the camera sits, nobody knows where the floor is that it looks at. */
    @Test
    public void aCameraThatNobodyKnowsShowsNoRobots() {
        mount = CameraMount.unmeasured().pitchUp(-10);
        watcher.begin(WIDTH, HEIGHT, FOCAL);
        watcher.matchStarted();
        assertNull(watcher.next());

        mount = SAID; // now it has found out
        drives(60, SAID.pitchUp(-12), false);
        assertTrue(tilt.isKnown());
        mount = CameraMount.unmeasured(); // somebody has moved it
        assertNull(watcher.next());
        assertFalse("what it has learned about that is no longer right", tilt.isKnown());
    }

    /** On the Driver Station, somebody looks at what it has found. */
    @Test
    public void drawsTheLastPicture() {
        List<String> texts = new ArrayList<>();
        FloorDrawing.Pen pen = new FloorDrawing.Pen() {
            @Override
            public void line(double x0, double y0, double x1, double y1, int color) {}

            @Override
            public void text(String text, double x, double y, int color) {
                texts.add(text);
            }
        };
        watcher.draw(pen);
        watcher.begin(WIDTH, HEIGHT, FOCAL);
        watcher.draw(pen);
        assertEquals("there is nothing to see yet", "[]", texts.toString());
        robotsIn(picture(1, 1, new Box(45, 0, 8, 14, 200, 30, 30)));
        watcher.draw(pen);
        // From the lens, which is 7 inches in front of the middle of this robot, to the front of the other one
        assertTrue(texts.toString(), texts.contains("30 in away") || texts.contains("31 in away"));
    }
}
