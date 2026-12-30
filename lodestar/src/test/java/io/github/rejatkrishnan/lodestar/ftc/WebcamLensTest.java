package io.github.rejatkrishnan.lodestar.ftc;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotSame;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.plan.CameraTilt;
import io.github.rejatkrishnan.lodestar.plan.FloorScan;
import io.github.rejatkrishnan.lodestar.plan.RobotWatcher;
import io.github.rejatkrishnan.lodestar.plan.Solid;
import java.util.Collections;
import org.firstinspires.ftc.robotcore.external.android.util.Size;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.junit.Test;

/** What the robot knows about its webcams. The FTC SDK has lens data for a few of them, and Lodestar has to notice when it has none. */
public class WebcamLensTest {
    private static final Size PICTURE = new Size(640, 480);

    @Test
    public void noticesALensThatNobodyKnows() {
        WebcamTags.Lens lens = new WebcamTags.Lens();
        assertTrue(lens.known); // until the camera has started
        lens.init(640, 480, null);
        assertFalse(lens.known);
        lens.init(640, 480, new CameraCalibration(null, PICTURE, 822.3f, 822.3f, 319.5f, 242.5f, new float[8], false, false));
        assertTrue(lens.known);
        lens.init(640, 480, CameraCalibration.forUnavailable(null, PICTURE));
        assertFalse(lens.known);
    }

    /** FIRST's app would stop the whole program, even in the middle of a match. OpenCV isn't there in a test, so each picture is one that fails. */
    @Test
    public void goesOnWithoutAPictureThatItCannotUse() {
        CameraMount front = CameraMount.at(7, 0, 9).pitchUp(-10);
        WebcamRobots webcam = new WebcamRobots("fails", front, () -> front);
        webcam.init(640, 480, null);
        assertNull(webcam.watcher.problem());
        webcam.processFrame(null, 0);
        String says = webcam.watcher.problem();
        assertTrue(says, says.startsWith("Lodestar couldn't use 1 picture because of a mistake in its own code: "));
        assertTrue(says, says.contains(" in WebcamRobots.java, line ") && says.contains("/issues"));
        webcam.processFrame(null, 0);
        assertTrue(webcam.watcher.problem().contains("2 pictures"));
        webcam.onDrawFrame(null, 640, 480, 1, 1, null);
        assertTrue(webcam.watcher.problem().contains("3 pictures"));
        assertTrue("the next program begins anew", new WebcamRobots("fails", front, () -> front).watcher.problem() == null);
    }

    /** What an autonomous has found out about the tilt of a camera helps driver control, too. */
    @Test
    public void theNextProgramKnowsTheTiltOfEachCamera() {
        CameraMount front = CameraMount.at(7, 0, 9).pitchUp(-10), back = CameraMount.at(-7, 0, 9).pitchUp(-10);
        CameraTilt first = WebcamRobots.tilt("front", front), other = WebcamRobots.tilt("back", back);
        FloorScan view = new FloorScan(160, 120, front, 160), real = view.at(front.pitchUp(-13));
        RobotWatcher.Field field = new RobotWatcher.Field() {
            @Override
            public boolean contains(double time, double ahead, double left) {
                return false;
            }

            @Override
            public double wallBehind(double x, double y, double ux, double uy) {
                return ux > 0.1 ? (70.67 - x) / ux : Double.NaN;
            }
        };
        for (int i = 0; i < 40; i++) {
            Pose here = Pose.of(2 * i - 40, 0, 0);
            first.learn(view, view.scan(Collections.singletonList(Solid.box("wall", 71.67, 0, 2, 145)), here, real), here, field);
        }
        assertEquals(-13, first.of(front).pitch, 0.6);
        CameraTilt next = WebcamRobots.tilt("front", front);
        assertNotSame(first, next);
        assertEquals(first.of(front).pitch, next.of(front).pitch, 1e-9);
        assertFalse("the other camera has seen nothing", WebcamRobots.tilt("back", back).isKnown() || other.isKnown());
        assertFalse("somebody has changed Robot.java, so it begins anew", WebcamRobots.tilt("front", front.pitchUp(-13)).isKnown());
    }
}
