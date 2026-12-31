package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.TagCamera;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.localization.TagSighting;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.sim.SimCamera;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.tuning.CameraCalibrator;
import java.util.List;
import org.junit.Before;
import org.junit.Test;

/** Nobody has plugged in a camera, or its cable comes loose. Its robot says so, and goes on without it. */
public class CameraFailsTest {
    private static class Robot extends LodestarRobot {
        Robot() {
            motors("fl", "fr", "bl", "br");
            pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            game(new Biobuzz());
            size(17, 15);
            hideDashboard();
        }
    }

    private static final class Two extends Robot {
        Two() {
            webcam("Webcam 1", CameraMount.at(7, 3, 9).pitchUp(40));
            limelight("limelight", CameraMount.at(7, -3, 9).pitchUp(-15));
        }
    }

    private final SimHardware world = new SimHardware(new SimConfig(), 7);
    private LodestarRobot robot;

    @Before
    public void freshApp() {
        TestRobot.restartApp();
        world.saveCalibration(TestRobot.tunedOnce());
    }

    private void init(LodestarRobot robot) {
        this.robot = robot;
        world.place(Pose.of(-46, -12.75, 0));
        robot.connect(world);
    }

    private void waits(double seconds) {
        for (double end = world.sim.seconds() + seconds; world.sim.seconds() < end; ) {
            robot.loopBeforeStart(true);
            world.advance(0.010);
        }
    }

    private void drives(double seconds) {
        for (double end = world.sim.seconds() + seconds; world.sim.seconds() < end; ) {
            robot.loop();
            world.advance(0.010);
        }
    }

    /** A camera needs a few seconds for its first picture. After that, there is still time to look at its cable, before START. */
    @Test
    public void saysBeforeStartThatACameraIsNotPluggedIn() {
        for (int missing = 0; missing < 2; missing++) {
            init(new Two());
            SimCamera camera = world.cameras().get(world.cameras().size() - 2 + missing); // the last two are this robot's
            camera.sends = false;
            waits(5.8);
            assertNull(robot.cameraProblem());
            waits(0.4);
            String name = missing == 0 ? "Webcam 1" : "limelight";
            assertEquals("\"" + name + "\" sends no pictures. Check its cable, and then press INIT again.", robot.cameraProblem());
            assertTrue(robot.problems().toString(), robot.problems().contains(robot.cameraProblem()));
            camera.sends = true; // it was only slow, such as a Limelight that has just been switched on
            waits(0.4);
            assertNull(robot.cameraProblem());
            robot.close();
        }
    }

    /** Also a picture without tags on it shows that the camera works. This robot looks at a wall for a minute. */
    @Test
    public void aCameraMaySeeNothing() {
        init(new Two());
        world.place(Pose.of(50, 50, 45));
        for (int i = 0; i < 60; i++) {
            drives(1);
            assertEquals(0, robot.drive.tagsInView());
            assertNull(robot.cameraProblem());
        }
    }

    /** The robot drives around, and then a cable comes loose. It says so within seconds, drives on, and takes the camera back later. */
    @Test
    public void saysWhichCableHasComeLoose() {
        init(new Two());
        waits(1);
        robot.drive.setPose(world.truePose());
        robot.run(robot.drive.goTo(44, -14, 180).then(robot.drive.goTo(-44, -14, 0)).repeatedly());
        drives(4);
        assertNull(robot.cameraProblem());
        world.cameras().get(0).sends = false;
        drives(1.8);
        assertNull("it may only be slow for a moment", robot.cameraProblem());
        drives(0.4);
        assertTrue(robot.cameraProblem(), robot.cameraProblem().startsWith("\"Webcam 1\" sends no pictures."));
        drives(20);
        assertTrue(robot.pose() + " instead of " + world.truePose(), robot.pose().distanceTo(world.truePose()) < 1.5);
        assertTrue("it still drives", robot.drive.velocity().speed() > 1 || robot.scheduler().using(robot.drive) != null);
        world.cameras().get(0).sends = true;
        drives(0.2);
        assertNull(robot.cameraProblem());
    }

    /** Whoever calibrates a camera that isn't plugged in has to hear that, and not to move the robot nearer to the tag. */
    @Test
    public void theCalibrationSaysSoToo() {
        init(new Two());
        world.cameras().get(0).sends = false;
        waits(1);
        String[] says = {"\"Webcam 1\" has sent no picture. Check its cable, and try again.", "The camera saw a tag from only 0 of 13 places."};
        for (int i = 0; i < 2; i++) {
            CameraCalibrator calibrator = new CameraCalibrator(robot, robot.drive.cameras().get(i));
            assertNull(calibrator.solve());
            assertTrue(calibrator.problem(), calibrator.problem().startsWith(says[i]));
        }
    }

    /** A team has made its own camera, and that doesn't say when its pictures come. */
    @Test
    public void aCameraMayNotTell() {
        class Own implements TagCamera {
            private CameraMount mount = CameraMount.at(7, 0, 9);

            @Override
            public String name() {
                return "own";
            }

            @Override
            public CameraMount mount() {
                return mount;
            }

            @Override
            public void setMount(CameraMount newMount) {
                mount = newMount;
            }

            @Override
            public void collect(TagMap map, List<TagSighting> out) {}

            @Override
            public void close() {}
        }

        class Third extends Robot {
            Third() {
                camera(new Own());
            }
        }

        init(new Third());
        drives(10);
        assertFalse(robot.drive.cameras().isEmpty());
        assertNull(robot.cameraProblem());
    }
}
