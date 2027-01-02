package io.github.rejatkrishnan.lodestar.tuning;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.season.Hives;
import io.github.rejatkrishnan.lodestar.sim.SimCamera;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.Random;
import org.junit.Test;

/** Nobody has measured where the camera sits. It is a Logitech C270, which sees less than most others. */
public class CameraCalibratorTest {
    /** One tile from the audience's wall and one from red's, looking at red's HIVE. */
    private static final Pose CROSSING = Pose.of(47.1, -47.1, 135);

    private static class Robot extends LodestarRobot {
        Robot(CameraMount mount, TagMap tags) {
            motors("fl", "fr", "bl", "br");
            pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            if (mount == null) webcam("Webcam 1");
            else webcam("Webcam 1", mount);
            game(new Biobuzz());
            if (tags != null) tags(tags);
            hideDashboard();
        }
    }

    private SimHardware hardware;
    private LodestarRobot robot;
    private Random random;
    private CameraCalibrator calibrator;

    private void begin(CameraMount code, CameraMount real, TagMap tags, Pose from, int seed) {
        random = new Random(seed);
        hardware = new SimHardware(new SimConfig(), seed);
        hardware.saveCalibration(TestRobot.tunedOnce());
        hardware.cameraAt = real;
        hardware.place(from);
        robot = new Robot(code, tags);
        robot.connect(hardware);
        lens();
        robot.drive.useCameras(false);
        calibrator = new CameraCalibrator(robot, robot.drive.cameras().get(0));
    }

    private void lens() {
        SimCamera camera = hardware.cameras().get(hardware.cameras().size() - 1);
        camera.focalPixels = 822;
        camera.halfWidth = 0.389;
        camera.halfHeight = 0.292;
    }

    private void step() {
        robot.loop();
        hardware.advance(0.008 + 0.006 * random.nextDouble());
    }

    private String place() {
        String says = null;
        for (int i = 0; i < 100; i++) {
            step();
            says = calibrator.place();
        }
        return says;
    }

    private CameraMount calibrate() {
        calibrator = new CameraCalibrator(robot, robot.drive.cameras().get(0));
        robot.run(calibrator.moves());
        for (int i = 0; i < 4000 && !calibrator.isFinished(); i++) {
            step();
            calibrator.look();
        }
        assertTrue(calibrator.isFinished());
        return calibrator.solve();
    }

    private static void assertIsLike(CameraMount real, CameraMount found) {
        assertEquals("ahead", real.forward, found.forward, 1.8); // half an inch off as a rule
        assertEquals("left", real.left, found.left, 1.5);
        assertEquals("height", real.up, found.up, 1.5);
        assertEquals("yaw", 0, Math.IEEEremainder(found.yaw - real.yaw, 360), 1.6);
        assertEquals("pitch", real.pitch, found.pitch, 1.2);
        assertEquals("roll", real.roll, found.roll, 2);
    }

    @Test
    public void nobodyHasToMeasureAnything() {
        CameraMount[] all = {
            CameraMount.at(7.5, 0.5, 8).pitchUp(38),
            CameraMount.at(3, -2, 12.5).pitchUp(28).yawLeft(-6).rollClockwise(4),
            CameraMount.at(9, 3, 5).pitchUp(48).yawLeft(8).rollClockwise(-3),
        };
        for (int i = 0; i < all.length; i++) {
            for (int up = 0; up < 2; up++) {
                begin(null, all[i], null, CROSSING, 20 + i);
                Biobuzz.lean(hardware.field, up == 0, i == 1);
                CameraMount found = calibrate();
                assertNotNull(calibrator.problem(), found);
                assertIsLike(all[i], found);
                assertNull(calibrator.note());
                assertTrue(calibrator.error() < 1.2);
            }
        }
    }

    /** It works the same way for a camera that looks backward or to the side. */
    @Test
    public void itMayLookAnywhere() {
        for (double yaw : new double[] {180, 90, -90}) {
            CameraMount real = CameraMount.at(yaw == 180 ? -7 : 1, yaw == 180 ? 1 : Math.signum(yaw) * 6.5, 10).yawLeft(yaw + 3).pitchUp(42);
            begin(null, real, null, Pose.of(CROSSING.x, CROSSING.y, 135 - yaw), 31);
            CameraMount found = calibrate();
            assertNotNull(calibrator.problem(), found);
            assertIsLike(real, found);
        }
    }

    /** The simulator on a laptop, and a dry run: nobody can measure a camera there, so it works right away. */
    @Test
    public void worksInTheSimulatorWithoutThat() {
        begin(null, null, null, CROSSING, 45);
        robot.drive.useCameras(true);
        for (int i = 0; i < 200; i++) step();
        assertNull(robot.cameraProblem());
        assertTrue(robot.drive.localization().accepted() > 0);
        assertTrue(Hives.of(robot).hasSeen(Alliance.RED));
    }

    /** A camera that sits anywhere is of no use. But once the robot has found out where, it is, also in the next program. */
    @Test
    public void untilThenTheCameraIsLeftOut() {
        CameraMount real = CameraMount.at(5, -1.5, 11).pitchUp(33).yawLeft(5);
        begin(null, real, null, CROSSING, 41);
        robot.drive.setPose(CROSSING);
        robot.drive.useCameras(true);
        for (int i = 0; i < 200; i++) step();
        assertEquals(0, robot.drive.localization().accepted());
        assertTrue(robot.drive.tagsInView() > 0);
        assertFalse("a guess can't tell which side of the HIVE is up", Hives.of(robot).hasSeen(Alliance.RED));
        assertEquals("The robot doesn't know yet where \"Webcam 1\" sits. It finds that out by itself while it drives around and turns a little with"
                + " AprilTags in view, or with \"Lodestar 4: Calibrate Camera\".", robot.cameraProblem());
        assertTrue(robot.pose().distanceTo(CROSSING) < 0.3);

        robot.drive.useCameras(false);
        CameraMount found = calibrate();
        assertNotNull(calibrator.problem(), found);
        robot.saveCamera("Webcam 1", found);
        RobotCalibration saved = RobotCalibration.parse(robot.calibration().toText());

        begin(null, real, null, CROSSING, 42);
        hardware.saveCalibration(saved);
        robot.connect(hardware);
        lens();
        assertTrue(robot.drive.cameras().get(0).mount().measured);
        robot.drive.setPose(Pose.of(CROSSING.x + 1, CROSSING.y - 0.5, 135)); // somebody has put it down a little beside its place
        for (Pose to : new Pose[] {Pose.of(48, -14, 180), Pose.of(44, 14, 175), CROSSING}) {
            Command drive = robot.drive.goTo(to);
            robot.run(drive);
            do step(); while (robot.scheduler().isRunning(drive));
        }
        assertTrue(robot.drive.localization().accepted() > 50);
        assertTrue(Hives.of(robot).hasSeen(Alliance.RED));
        assertNull(robot.cameraProblem());
        assertEquals(0, robot.pose().distanceTo(hardware.sim.truePose()), 1.3);
    }

    @Test
    public void saysHowTheRobotHasToStand() {
        CameraMount real = CameraMount.at(7, 0, 9).pitchUp(40);
        begin(null, real, null, CROSSING, 51);
        assertNull(place());
        String[] says = {"It sees no tag.", "The tag is near the top", "The tag is on the left", "The tag is on the right", "The tag is far away."};
        Pose[] stands = {
            Pose.of(47, -47, 0), Pose.of(41.5, -41.5, 135), Pose.of(-47.1, -47.1, 28), Pose.of(47.1, -47.1, 152), Pose.of(58, 58, -112)
        };
        for (int i = 0; i < says.length; i++) {
            CameraMount its = i == 4 ? CameraMount.at(7, 0, 9).pitchUp(24) : real;
            begin(null, its, null, stands[i], 52);
            String place = place();
            assertTrue(says[i] + " " + place, place != null && place.startsWith(says[i]));
        }
    }

    /** A HIVE's tags hang at one of two heights, 14 inches apart. If the lens can be at both places, somebody has to look. */
    @Test
    public void onlyAPersonKnowsSomeHeights() {
        double[] heights = {9, 2.5, 16.5};
        for (double height : heights) {
            CameraMount real = CameraMount.at(6, 0, height).pitchUp(height > 10 ? 34 : 40);
            begin(null, real, null, CROSSING, 61);
            Biobuzz.lean(hardware.field, height < 5, height > 5); // the two openings that it sees are both down, or both up
            CameraMount found = calibrate();
            assertNotNull(calibrator.problem(), found);
            double other = calibrator.otherHeight();
            if (height == 9) assertTrue(Double.isNaN(other));
            else if (Math.abs(found.up - height) > 5) assertEquals(height, other, 1.5);
            else assertEquals(height > 10 ? height - 14.2 : height + 14.2, other, 1.5);
            assertEquals(height, Math.abs(found.up - height) > 5 ? found.atHeight(other).up : found.up, 1.5);
        }
    }

    /** A team has taped a tag to a wall and not said how high. */
    @Test
    public void aTagThatHangsElsewhereDoesNotChangeTheHeight() {
        CameraMount real = CameraMount.at(6, 1, 8).pitchUp(20);
        TagMap says = new TagMap().tag(34, 3.25, 20, -20, 60);
        for (boolean measured : new boolean[] {true, false}) {
            begin(measured ? CameraMount.at(6, 0, 8.4).pitchUp(20) : null, real, says, CROSSING, 71);
            hardware.field.shift("34", 0, 0, 24 - 60);
            CameraMount found = calibrate();
            assertNotNull(calibrator.problem(), found);
            assertEquals(measured ? 8.4 : 9, found.up, 1e-6);
            assertEquals(real.pitch, found.pitch, 1.5);
            assertEquals("The tags do not hang as high as the map says, so the height of the lens is "
                    + (measured ? "still the one from Robot.java: 8.4 in." : "only a guess: 9.0 in."), calibrator.note());
        }
    }

    /** Somebody bumps into the HIVE, once or all the time. */
    @Test
    public void aTagThatMovesDoesNotLeadAstray() {
        CameraMount real = CameraMount.at(7, 0, 9).pitchUp(40);
        for (int at = 200; at <= 1400; at += 400) {
            begin(null, real, null, CROSSING, 81);
            robot.run(calibrator.moves());
            for (int i = 0; i < 4000 && !calibrator.isFinished(); i++) {
                step();
                calibrator.look();
                if (i == at) Biobuzz.lean(hardware.field, true, true);
            }
            CameraMount found = calibrator.solve();
            if (found != null) assertIsLike(real, found);
        }
        begin(null, real, null, CROSSING, 82);
        robot.run(calibrator.moves());
        for (int i = 0; i < 4000 && !calibrator.isFinished(); i++) {
            step();
            calibrator.look();
            if (i % 100 == 0) hardware.field.shift("", 5 * random.nextGaussian(), 5 * random.nextGaussian(), 5 * random.nextGaussian());
        }
        assertNull(calibrator.solve());
        assertTrue(calibrator.problem(), calibrator.problem().contains("Did a tag move"));
    }

    @Test
    public void saysItInWords() {
        assertEquals("Its lens is 7.2 in in front of the robot's middle, 0.4 in right of it and 8.8 in above the floor. It points 38 degrees up.",
                CameraCalibrator.describe(CameraMount.at(7.2, -0.4, 8.8).pitchUp(38.2).yawLeft(0.4)));
        String back = "Its lens is 5.0 in behind the robot's middle, 1.0 in left of it and 12.0 in above the floor. It looks to the back, ";
        assertEquals(back + "2 degrees toward the right, and points 10 degrees down.",
                CameraCalibrator.describe(CameraMount.at(-5, 1, 12).pitchUp(-10).yawLeft(-178)));
        assertEquals(back + "9 degrees toward the left, and points 30 degrees up. It hangs upside down.",
                CameraCalibrator.describe(CameraMount.at(-5, 1, 12).pitchUp(30).yawLeft(171).rollClockwise(-179)));
        String beside = "Its lens is 0.0 in in front of the robot's middle, 7.0 in left of it and 8.0 in above the floor. It ";
        assertEquals(beside + "looks to the left, and points 0 degrees up.",
                CameraCalibrator.describe(CameraMount.at(0, 7, 8).yawLeft(90.4)));
        assertEquals(beside + "looks to the left, 20 degrees toward the front, and points 5 degrees up. It lies on its side.",
                CameraCalibrator.describe(CameraMount.at(0, 7, 8).pitchUp(5).yawLeft(70).rollClockwise(92)));
        assertEquals(beside + "looks to the right, 15 degrees toward the front, and points 5 degrees up.",
                CameraCalibrator.describe(CameraMount.at(0, 7, 8).pitchUp(5).yawLeft(-75).rollClockwise(3)));
        assertEquals(beside + "points 5 degrees up and 12 to the right.",
                CameraCalibrator.describe(CameraMount.at(0, 7, 8).pitchUp(5).yawLeft(348)));
    }
}
