package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Commands;
import io.github.rejatkrishnan.lodestar.ftc.LodestarAuto;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.CameraReport;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.sim.SimCamera;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.tuning.CameraCalibrator;
import java.util.Random;
import org.junit.Test;

/** A robot that drives around the HIVEs and watches their tags with a camera that is not quite where the code says. */
public class CameraTest {
    private static final CameraMount CODE = CameraMount.at(7, 0, 9).pitchUp(40);
    private static final Pose START = Pose.of(-46, -12.75, 0);
    private static final double[][] SPOTS = {
        {44, -12.75, 180}, {-44, -12.75, 0}, {44, 14, 175}, {-44, 14, 5}, {38, -44, 125}, {-38, -44, 55}, {38, 44, -125},
        {-38, 44, -55}
    };

    /** From here a camera sees a HIVE. */
    private static final double[][] VIEWS = {
        {56, -14, 180}, {-56, -14, 0}, {56, 14, 180}, {-56, 14, 0}, {50, -46, 142}, {-50, -46, 38}, {50, 46, -142}, {-50, 46, -38}
    };

    private SimHardware hardware;
    private LodestarRobot robot;
    private Random random;

    /** @param real where the camera really is, or null for about where the code says */
    private void begin(CameraMount code, CameraMount real, int seed) {
        makeHardware(real, seed);
        robot = new TestRobot(false, code);
        robot.connect(hardware);
        Biobuzz.lean(hardware.field, false, false);
        robot.drive.setPose(START);
    }

    private void makeHardware(CameraMount real, int seed) {
        random = new Random(seed);
        hardware = new SimHardware(new SimConfig(), seed);
        hardware.saveCalibration(TestRobot.tunedOnce());
        hardware.cameraAt = real;
        hardware.place(START);
    }

    private double off() {
        return robot.pose().distanceTo(hardware.sim.truePose());
    }

    private void stand(double seconds) {
        for (double end = hardware.sim.seconds() + seconds; hardware.sim.seconds() < end; ) step();
    }

    private void step() {
        robot.loop();
        hardware.advance(0.008 + 0.006 * random.nextDouble());
    }

    /** Drives from spot to spot, and returns the furthest the robot was from where it thought, at a stop. */
    private double drive(double seconds) {
        double worst = 0;
        for (double end = hardware.sim.seconds() + seconds; hardware.sim.seconds() < end; ) {
            double[] to = SPOTS[random.nextInt(SPOTS.length)];
            Command go = robot.drive.goTo(to[0] + 5 * random.nextGaussian(), to[1] + 5 * random.nextGaussian(), to[2]);
            robot.run(go);
            for (int i = 0; i < 1000 && robot.scheduler().isRunning(go); i++) step();
            stand(0.5);
            worst = Math.max(worst, off());
        }
        return worst;
    }

    /** Odometry drifts away over a match. A camera measured with a ruler has to keep the robot in its place, and not get blamed. */
    @Test
    public void aRulerIsEnough() {
        for (int seed = 1; seed <= 5; seed++) {
            begin(CODE, null, seed);
            hardware.pods.scaleError = 0.004;
            hardware.pods.gyroDrift = 0.0006;
            drive(20);
            double worst = drive(60);
            assertTrue("robot " + seed + " was " + worst + " in off", worst < 1.6);
            assertNull(robot.cameraProblem());
        }
    }

    /** Ten minutes of practice in one go, with a gyro that turns away by two degrees a minute. */
    @Test
    public void aLongPracticeEndsAsItBegan() {
        begin(CODE, null, 6);
        hardware.pods.scaleError = 0.004;
        hardware.pods.gyroDrift = 0.0006;
        drive(20);
        double worst = drive(580);
        assertTrue("it was " + worst + " in off", worst < 2);
        assertNull(robot.cameraProblem());
    }

    @Test
    public void findsOutHowTheCameraReallySits() {
        CameraMount real = CameraMount.at(7.6, -0.7, 9.2).yawLeft(7).pitchUp(29).rollClockwise(1);
        for (int seed = 11; seed <= 14; seed++) {
            begin(CODE, real, seed);
            drive(30);
            double worst = drive(30);
            assertTrue("robot " + seed + " was " + worst + " in off", worst < 1.6);
            CameraReport report = robot.drive.localization().report(robot.drive.cameras().get(0).mount());
            assertEquals(7, report.found.yaw, 1.5);
            assertEquals(29, report.found.pitch, 1.5);
            assertEquals(7.6, report.found.forward, 1.5);
            assertEquals(-0.7, report.found.left, 1.5);
            String problem = robot.cameraProblem();
            assertTrue(problem, problem.startsWith("The camera is set up as pitchUp(40), yawLeft(0), but the tags say pitchUp("));
        }
    }

    /** A tag can hang at two heights, so a camera with a wrong tilt could take one for the other. */
    @Test
    public void findsTheRealTilt() {
        for (int tilt = 26; tilt <= 54; tilt += 4) {
            begin(CODE, CameraMount.at(7, 0, 9).pitchUp(tilt), tilt);
            drive(25);
            double worst = drive(20);
            assertTrue("with pitchUp(" + tilt + ") it was " + worst + " in off", worst < 1.6);
        }
    }

    /** Another robot pushes it aside while its odometry wheels are off the floor. */
    @Test
    public void findsItselfAfterAHit() {
        for (int seed = 71; seed <= 74; seed++) {
            begin(CODE, null, seed);
            drive(20);
            Pose at = hardware.sim.truePose();
            hardware.place(new Pose(at.x + 3, at.y - 4, at.heading));
            assertTrue(off() > 3);
            drive(8);
            double worst = drive(12);
            assertTrue("robot " + seed + " was " + worst + " in off", worst < 1.6);
        }
    }

    @Test
    public void aHiveThatTipsDoesNotMoveTheRobot() {
        begin(CODE, null, 21);
        drive(15);
        for (int i = 0; i < 6; i++) {
            Biobuzz.lean(hardware.field, i % 2 == 0, i % 4 < 2);
            double worst = drive(8);
            assertTrue("it was " + worst + " in off", worst < 1.6);
        }
    }

    /** In driver control, people may have carried the robot anywhere. */
    @Test
    public void driverControlGoesWhereTheTagsSay() {
        begin(CODE, null, 31);
        hardware.place(Pose.of(44, 14, 180)); // and not at START
        robot.drive.setPose(Pose.of(10, 60, 175));
        stand(1);
        assertTrue("it was " + off() + " in off", off() < 6);
        double worst = drive(25);
        worst = drive(15);
        assertTrue("it was " + worst + " in off", worst < 1.6);
    }

    @Test
    public void saysWhenAllTagsAreTooHigh() {
        begin(CameraMount.at(7, 0, 45).pitchUp(40), CODE, 42);
        stand(4);
        String problem = robot.cameraProblem();
        assertTrue(problem, problem.contains("sees all tags") && problem.contains("in too high"));
    }

    // ---- When nobody says where the robot is ---------------------------------------------------------------

    /** A new OpMode on the same robot. */
    private void nextOpMode() {
        if (robot != null) robot.close();
        robot = new TestRobot(false, CODE);
        robot.connect(hardware);
        Biobuzz.lean(hardware.field, false, false);
    }

    private double turnedBy() {
        return Math.abs(robot.pose().headingErrorDegrees(hardware.sim.truePose()));
    }

    private void assertFound(String what, double inches, double degrees) {
        String how = what + ": it was " + off() + " in and " + turnedBy() + " degrees off";
        assertTrue(how, off() < inches && turnedBy() < degrees);
    }

    /** Somebody puts the robot down anywhere and starts driver control, with no autonomous before it. */
    @Test
    public void findsOutWhereItStandsAndWhichWayItFaces() {
        for (int i = 0; i < VIEWS.length; i++) {
            makeHardware(null, 100 + i);
            double[] at = VIEWS[i];
            hardware.place(Pose.of(at[0], at[1], at[2] + 5 * random.nextGaussian()));
            robot = null;
            nextOpMode();
            assertTrue(robot.drive.isLost());
            stand(1.5);
            assertFalse("spot " + i, robot.drive.isLost());
            assertFound("spot " + i, 4, 5);
            drive(10);
            double worst = drive(10);
            assertTrue("robot " + i + " was " + worst + " in off", worst < 1.6);
            assertNull(robot.cameraProblem());
        }
    }

    /**
     * Somebody lifts the robot and puts it down a foot further. The odometry misses that. At these spots the camera then sees another
     * tag than before, or one less, and what it saw before must not be mixed with what it sees now.
     */
    @Test
    public void noticesThatSomebodyLiftedIt() {
        double[][] spots = {{48, 25, -169}, {-58, -26, 6}, {49, -16, -176}, {-50, -9, -13}, {-48, 44, -27}, {-40, 0, -17}};
        int seen = 0;
        for (int i = 0; i < 4 * spots.length; i++) {
            double[] at = spots[i / 4];
            makeHardware(null, 150 + i);
            hardware.place(Pose.of(at[0], at[1], at[2]));
            robot = null;
            nextOpMode();
            stand(3);
            double way = Math.toRadians(90 * i);
            hardware.place(Pose.of(at[0] + 12 * Math.cos(way), at[1] + 12 * Math.sin(way), at[2]));
            stand(0.8);
            if (robot.drive.tagsInView() == 0) continue; // now it looks past the HIVE
            seen++;
            for (int k = 0; k < 5; k++) {
                assertFound("spot " + i, 3, 5);
                stand(0.6);
            }
            assertNull(robot.cameraProblem());
        }
        assertTrue("only " + seen + " of them see tags", seen >= 16);
    }

    /**
     * After an autonomous, somebody carries the robot elsewhere and starts driver control there. While it stands still, it may rarely
     * think for a while that its camera was turned, and not the robot. The first drive settles that.
     */
    @Test
    public void findsItselfAfterSomebodyCarriedIt() {
        int right = 0, all = 2 * VIEWS.length;
        for (int i = 0; i < all; i++) {
            begin(CODE, null, 120 + i);
            drive(5);
            double[] at = VIEWS[i % VIEWS.length];
            hardware.place(Pose.of(at[0], at[1], at[2]));
            nextOpMode();
            robot.drive.resume(180);
            assertFalse(robot.drive.isLost());
            stand(2.5);
            if (off() < 4 && turnedBy() < 5) right++;
            drive(5);
            assertFound("spot " + i + " after a drive", 5, 5);
        }
        assertTrue("found itself only " + right + " of " + all + " times", right >= all - 3);
    }

    /** What the robot has learned about its camera in autonomous, driver control knows from the first tag on. */
    @Test
    public void driverControlKnowsWhatAutonomousHasLearned() {
        begin(CODE, CODE.yawLeft(14), 131);
        robot.drive.localization().farthestMove(12);
        stand(2);
        drive(15);
        nextOpMode();
        robot.drive.resume(180);
        stand(1);
        assertFound("with a turned camera", 1.6, 1.5);
        CameraReport report = robot.drive.localization().report(robot.drive.cameras().get(0).mount());
        assertEquals(14, report.found.yaw, 1.5);
    }

    /** Its camera sees no tag at first. When it does, the robot must not drive or turn to where it thought it was. */
    @Test
    public void staysPutWhenItFindsOutWhereItIs() {
        for (int way = 0; way < 2; way++) {
            makeHardware(null, 140 + way);
            Pose stands = Pose.of(42, 16, -170);
            hardware.place(stands);
            robot = null;
            nextOpMode();
            SimCamera camera = hardware.cameras().get(hardware.cameras().size() - 1);
            double range = camera.maxRange;
            camera.maxRange = 0;
            robot.run(way == 0 ? robot.drive.holdPosition() : robot.drive.sticks(() -> 0.2, () -> 0, () -> 0));
            stand(1);
            assertTrue(robot.drive.isLost());
            Pose before = hardware.sim.truePose();
            camera.maxRange = range;
            stand(1.5);
            assertFalse(robot.drive.isLost());
            Pose after = hardware.sim.truePose();
            assertEquals("it turned", 0, after.headingErrorDegrees(before), 4);
            assertTrue("it drove " + after.distanceTo(before) + " in", after.distanceTo(before) < (way == 0 ? 1 : 15));
        }
    }

    // ---- In an autonomous --------------------------------------------------------------------------------

    private static final class Auto extends LodestarAuto {
        final Pose start;
        final TestRobot robot = use(new TestRobot(false, CODE));

        Auto(Pose start) {
            this.start = start;
        }

        @Override
        protected Pose startPose() {
            return start;
        }

        @Override
        protected Command plan() {
            return Commands.sequence(robot.drive.goTo(-30, -45, 60), Commands.waitSeconds(1), robot.drive.goTo(start));
        }
    }

    /** Presses INIT and waits until the autonomous is ready for START. */
    private Auto init(CameraMount real, Pose start, Pose standsAt) {
        makeHardware(real, 51);
        hardware.place(standsAt);
        Auto auto = new Auto(start);
        robot = auto.robot;
        robot.connect(hardware);
        Biobuzz.lean(hardware.field, false, false);
        auto.prepare();
        for (int i = 0; i < 700; i++) {
            auto.tickBeforeStart();
            hardware.advance(0.010);
        }
        return auto;
    }

    private void play(Auto auto) {
        auto.startPressed();
        for (int i = 0; i < 1500 && !auto.isFinished(); i++) {
            auto.tick();
            hardware.advance(0.010);
        }
        assertTrue(auto.isFinished());
    }

    /**
     * The robot knows where it starts. A camera that points elsewhere than Robot.java says must not talk it out of that. It finds
     * out how the camera is turned instead, and says so.
     */
    @Test
    public void aCameraTurnedTheWrongWayIsFoundOut() {
        for (int yaw : new int[] {8, 14, 25, -40, 180}) { // forgetting the minus sign of 20 degrees makes 40
            Pose start = yaw == 180 ? START.withHeadingDegrees(180) : START;
            Auto auto = init(CODE.yawLeft(yaw), start, start);
            String with = "turned by " + yaw + ", it was " + off() + " in off. It said: " + robot.cameraProblem();
            assertTrue(with, off() < 1);
            if (yaw > 8) {
                String says = robot.cameraProblem(), before = "change the camera to yawLeft(";
                assertTrue(with, says.contains("If this is the right program") && says.contains(before));
                String found = says.substring(says.indexOf(before) + before.length(), says.lastIndexOf(')'));
                assertEquals(with, 0, Pose.of(0, 0, yaw).headingErrorDegrees(Pose.of(0, 0, Integer.parseInt(found))), 3);
            }
            play(auto);
            assertTrue("turned by " + yaw + ", it ended " + off() + " in off", off() < 1.6);
        }
    }

    @Test
    public void saysWhenTheRobotStartsInTheWrongPlace() {
        init(null, START, START);
        assertNull(robot.cameraProblem());
        assertTrue("moved the start by " + off(), off() < 1);
        Pose[] wrong = {
            Pose.of(START.x, START.y + 24, 0), // one tile further
            Pose.of(START.x + 12, START.y, 0),
            Pose.of(46, 12.75, 180), // red's program on the blue side
            Pose.of(50, 46, -135)
        };
        for (Pose standsAt : wrong) {
            init(null, START, standsAt);
            String says = robot.cameraProblem();
            assertTrue(standsAt + ": " + says, says != null && says.contains("from where they should be. Is this the right"
                    + " program, does the robot stand where it starts, and is the camera where Robot.java says?"));
        }
    }

    // ---- What was measured before ------------------------------------------------------------------------

    private boolean odometryFails;

    /** What "Lodestar 4: Calibrate Camera" does, in front of a HIVE. */
    private CameraCalibrator calibrate() {
        hardware.place(Pose.of(-52, -14, 3));
        robot.drive.useCameras(false);
        CameraCalibrator calibrator = new CameraCalibrator(robot, robot.drive.cameras().get(0));
        robot.run(calibrator.moves());
        for (int i = 0; i < 4000 && !calibrator.isFinished(); i++) {
            step();
            calibrator.look();
            if (i == 300 && odometryFails) hardware.restartOdometry();
        }
        return calibrator;
    }

    /** It compares what the camera sees with how far the robot has driven. */
    @Test
    public void theCalibrationNeedsAnOdometryThatWorks() {
        begin(CODE, CameraMount.at(8, -0.8, 9).yawLeft(4).pitchUp(35), 81);
        odometryFails = true;
        CameraCalibrator calibrator = calibrate();
        assertNull(calibrator.solve());
        assertTrue(calibrator.problem(), calibrator.problem().startsWith("The odometry did not work all the time"));
        odometryFails = false;
        assertNotNull(calibrate().solve());
    }

    @Test
    public void theCalibrationFindsTheCamera() {
        CameraMount real = CameraMount.at(8, -0.8, 9).yawLeft(4).pitchUp(35).rollClockwise(1.5);
        for (int seed = 81; seed <= 83; seed++) {
            begin(CODE, real, seed);
            CameraCalibrator calibrator = calibrate();
            CameraMount found = calibrator.solve();
            assertNotNull(calibrator.problem(), found);
            assertEquals(8, found.forward, 1.5); // half an inch off as a rule
            assertEquals(-0.8, found.left, 1.5);
            assertEquals(4, found.yaw, 1.8);
            assertEquals(35, found.pitch, 1);
        }
    }

    /** The FTC SDK has the lens data of a few webcams only. Any other shows everything too near or too far. */
    @Test
    public void anUnknownLensIsMeasuredToo() {
        CameraMount real = CameraMount.at(7.4, 0.5, 9).yawLeft(-2).pitchUp(37);
        for (double nearer : new double[] {-0.35, -0.1, 0.25, 0.5}) {
            begin(CODE, real, 91);
            setLens(nearer);
            stand(1);
            assertEquals(0, robot.drive.localization().accepted());
            assertTrue(robot.cameraProblem(), robot.cameraProblem().startsWith("The robot doesn't know yet what the lens of \"camera\" is like."));

            CameraCalibrator calibrator = calibrate();
            CameraMount found = calibrator.solve();
            assertNotNull(calibrator.problem(), found);
            assertEquals(1, (1 + found.stretch) / (1 + nearer), 0.05);
            robot.saveCamera("camera", found);
            RobotCalibration saved = RobotCalibration.parse(robot.calibration().toText());

            begin(CODE, real, 92);
            hardware.saveCalibration(saved);
            robot.connect(hardware);
            robot.drive.setPose(START);
            setLens(nearer);
            drive(20);
            double worst = drive(20);
            assertTrue("with a lens " + nearer + " it was " + worst + " in off", worst < 1.6);
            assertNull(robot.cameraProblem());
        }
    }

    private void setLens(double nearer) {
        SimCamera camera = hardware.cameras().get(hardware.cameras().size() - 1);
        camera.knowsLens = false;
        camera.nearer = nearer;
    }

    @Test
    public void theCalibrationNoticesAWrongTagSize() {
        for (double tooSmall : new double[] {0.2, -0.2}) {
            begin(CODE, null, 84);
            hardware.cameras().get(0).tooSmall = tooSmall;
            CameraCalibrator calibrator = calibrate();
            assertNull(calibrator.solve());
            assertTrue(calibrator.problem(), calibrator.problem().contains("Is it printed at full size?"));
        }
    }

    /** After somebody has moved the camera and changed Robot.java, an old calibration must not count any more. */
    @Test
    public void aCalibrationCountsUntilRobotJavaChanges() {
        begin(CODE, null, 61);
        CameraMount measured = CameraMount.at(7.3, 0.2, 9).yawLeft(1.5).pitchUp(38.6).rollClockwise(-0.7);
        robot.saveCamera("camera", measured);
        RobotCalibration saved = RobotCalibration.parse(robot.calibration().toText());
        for (boolean moved : new boolean[] {false, true}) {
            SimHardware again = new SimHardware(new SimConfig(), 62);
            again.saveCalibration(saved);
            robot = new TestRobot(false, moved ? CameraMount.at(-5, 0, 9).pitchUp(40).yawLeft(180) : CODE);
            robot.connect(again);
            CameraMount used = robot.drive.cameras().get(0).mount();
            assertEquals(moved ? 180 : 1.5, used.yaw, 1e-6);
            assertEquals(moved ? -5 : 7.3, used.forward, 1e-6);
        }
    }
}
