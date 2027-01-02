package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.Gamepad;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.ftc.LodestarAuto;
import io.github.rejatkrishnan.lodestar.ftc.LodestarTeleOp;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.sim.MemoryLogs;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.tuning.CameraCalibrator;
import java.lang.reflect.Proxy;
import java.util.Random;
import org.junit.Before;
import org.junit.Test;

/** A robot with a camera that nobody has measured finds out by itself where that sits, and where it stands, while somebody drives. */
public class FindsItsCameraTest {
    private static final CameraMount USUAL = CameraMount.at(6.2, -0.8, 9.9).yawLeft(2.5).pitchUp(36).rollClockwise(-1);
    private static final Pose START = Pose.of(50, 20, 170);

    private final Random random = new Random(3);
    private SimHardware hardware;
    private LodestarRobot robot;
    private Driving driving;
    private CameraMount real = USUAL;

    /** Runs after every loop. */
    private Runnable watch = () -> {};

    /** Driver control, and somebody who steers from what they see. */
    private static final class Driving extends LodestarTeleOp {
        private final LodestarRobot robot;
        private double ahead, aside, turn;

        Driving(LodestarRobot robot) {
            this.robot = use(robot);
            gamepad1 = new Gamepad();
        }

        @Override
        protected void bindings() {
            robot.scheduler().whenIdle(robot.drive, robot.drive.sticks(() -> ahead, () -> aside, () -> turn).robotCentric());
        }
    }

    /** An autonomous that turns a lot in front of the HIVE. */
    private static final class Auto extends LodestarAuto {
        private final LodestarRobot robot;

        Auto(LodestarRobot robot) {
            this.robot = use(robot);
        }

        @Override
        protected Pose startPose() {
            return START;
        }

        @Override
        protected Command plan() {
            return sequence(robot.drive.goTo(54, -34, 130), robot.drive.goTo(44, -8, 180), robot.drive.goTo(56, 30, 225), robot.drive.goTo(46, 0, 165),
                    robot.drive.goTo(50, 20, 200));
        }
    }

    @Before
    public void switchOn() {
        TestRobot.restartApp();
        hardware = new SimHardware(new SimConfig(), 11);
        hardware.saveCalibration(TestRobot.tunedOnce());
        hardware.place(START);
    }

    private static TestRobot unmeasured() {
        return new TestRobot(false, CameraMount.unmeasured());
    }

    /** Presses INIT for driver control, waits a second, and presses START. */
    private void start(LodestarRobot next) {
        pressInit(next);
        driving.startPressed();
    }

    private void pressInit(LodestarRobot next) {
        robot = next;
        hardware.cameraAt = real;
        driving = new Driving(robot);
        robot.connect(hardware);
        Biobuzz.lean(hardware.field, true, false);
        driving.prepare();
        for (int i = 0; i < 100; i++) {
            driving.tickBeforeStart();
            hardware.advance(0.010);
        }
    }

    private void drive(double seconds) {
        for (double end = hardware.sim.seconds() + seconds; hardware.sim.seconds() < end; ) {
            driving.tick();
            watch.run();
            hardware.advance(0.008 + 0.008 * random.nextDouble());
        }
    }

    /** Steers the robot to a place where its camera looks at the HIVE, give or take some degrees. */
    private void driveTo(double x, double y, double aside) {
        double to = Math.atan2(-y, -x) + Math.toRadians(aside - real.yaw);
        for (double end = hardware.sim.seconds() + 8; hardware.sim.seconds() < end; drive(0.005)) {
            Pose p = hardware.truePose();
            double dx = x - p.x, dy = y - p.y, away = Math.hypot(dx, dy), off = Angles.wrap(to - p.heading), c = Math.cos(p.heading), s = Math.sin(p.heading);
            if (away < 4 && Math.abs(off) < 0.15) break;
            double v = Math.min(0.6, away / 20) / Math.max(1, away);
            driving.ahead = v * (c * dx + s * dy);
            driving.aside = v * (c * dy - s * dx);
            driving.turn = Math.max(-0.5, Math.min(0.5, 0.6 * off));
        }
        driving.ahead = driving.aside = driving.turn = 0;
    }

    private void driveAround() {
        driveTo(54, -36, 12);
        driveTo(45, -8, -14);
        driveTo(57, 26, 18);
        driveTo(46, 44, -10);
        driveTo(58, 6, 5);
    }

    private CameraMount mount() {
        return robot.drive.cameras().get(0).mount();
    }

    private CameraMount saved() {
        return hardware.loadCalibration().cameras.get("camera");
    }

    private void assertFound(CameraMount found) {
        assertNotNull("it hasn't found its camera", found);
        String what = found + " instead of " + real;
        assertTrue(what, found.measured);
        double inches = Math.max(Math.abs(found.up - real.up), Math.hypot(found.forward - real.forward, found.left - real.left));
        double degrees = Math.max(Math.abs(Math.IEEEremainder(found.yaw - real.yaw, 360)), Math.abs(found.pitch - real.pitch));
        assertEquals(what, 0, inches, 2.3);
        assertEquals(what, 0, degrees, 2);
        assertEquals(what, 0, Math.IEEEremainder(found.roll - real.roll, 360), 2);
        assertTrue(what + ", and says that this is right to " + found.inchesWithin + " in", inches < 0.5 + 3 * found.inchesWithin);
        assertTrue(what + ", and says that this is right to " + found.degreesWithin + " degrees", degrees < 0.5 + 3 * found.degreesWithin);
    }

    private void assertKnowsItsPlace(double inches) {
        Pose truth = hardware.truePose();
        assertFalse("it still guesses", robot.drive.localization().isGuess());
        assertEquals(robot.pose() + " instead of " + truth, 0, robot.pose().distanceTo(truth), inches);
        assertEquals(robot.pose() + " instead of " + truth, 0, robot.pose().headingErrorDegrees(truth), 2.5);
    }

    @Test
    public void findsItsCameraAndItsPlaceWhileSomebodyDrives() {
        CameraMount[] all = {USUAL, CameraMount.at(-6.5, 1.5, 8).yawLeft(177).pitchUp(40), CameraMount.at(1, 6, 11).yawLeft(88).pitchUp(32).rollClockwise(2),
            CameraMount.at(7, 0.5, 12).yawLeft(-2).pitchUp(35).rollClockwise(180)};
        for (CameraMount each : all) {
            switchOn();
            real = each;
            start(unmeasured());
            assertTrue(robot.cameraProblem(), robot.cameraProblem().startsWith("The robot doesn't know yet where \"camera\" sits. It finds that out by"
                    + " itself while it drives around and turns a little with AprilTags in view"));
            assertTrue(robot.drive.isLost());
            assertEquals(" until it has driven around a little with tags in view", robot.drive.untilItKnows());
            assertNull(robot.cameraFound());
            driveAround();
            assertFound(mount());
            assertFound(saved());
            assertKnowsItsPlace(1.5);
            assertNull(robot.cameraProblem());
            assertEquals("\"camera\" found. " + CameraCalibrator.describe(saved()), robot.cameraFound());
            driveAround();
            assertFound(mount());
            assertKnowsItsPlace(1.5);
            assertTrue("it has used only " + robot.drive.localization().accepted(), robot.drive.localization().accepted() > 100);
            robot.close();
        }
    }

    @Test
    public void knowsItRightAwayInTheNextProgram() {
        start(unmeasured());
        driveAround();
        robot.close();
        assertFound(saved());

        TestRobot.restartApp(); // somebody has switched it off and carried it elsewhere
        hardware.place(Pose.of(48, -30, 148));
        pressInit(unmeasured());
        assertFound(mount());
        assertNull(robot.cameraProblem());
        assertNull("that is no news", robot.cameraFound());
        drive(1);
        assertKnowsItsPlace(2);
        double before = saved().inchesWithin;
        driving.startPressed();
        driveAround();
        driveAround();
        assertFound(mount());
        assertTrue(saved().inchesWithin + " in after " + before, saved().inchesWithin <= before);
    }

    /** An autonomous from INIT to its end. */
    private void runAuto() {
        robot = unmeasured();
        hardware.cameraAt = real;
        Auto auto = new Auto(robot);
        robot.connect(hardware);
        Biobuzz.lean(hardware.field, true, false);
        auto.prepare();
        for (int i = 0; i < 100; i++) {
            auto.tickBeforeStart();
            hardware.advance(0.010);
        }
        auto.startPressed();
        for (int i = 0; i < 1600; i++) {
            auto.tick();
            watch.run();
            hardware.advance(0.010);
        }
    }

    @Test
    public void anAutonomousOnlySavesItForTheNextProgram() {
        watch = () -> assertEquals("it has gone on as it has begun", 0, robot.drive.localization().accepted());
        runAuto();
        watch = () -> {};
        assertFound(saved());
        assertFalse(mount().measured);
        assertEquals("The robot has found out where \"camera\" sits. From the next program on, it uses that camera.", robot.cameraProblem());
        assertEquals("\"camera\" found. " + CameraCalibrator.describe(saved()), robot.cameraFound());
        assertKnowsItsPlace(1.5);
        robot.close();

        start(unmeasured());
        assertFound(mount());
        driveAround();
        assertTrue(robot.drive.localization().accepted() > 50);
        assertKnowsItsPlace(1.5);
    }

    /** Another robot has hit the camera since the last program. */
    @Test
    public void findsItAgainAfterSomebodyHasMovedIt() {
        start(unmeasured());
        driveAround();
        robot.close();
        assertFound(saved());

        TestRobot.restartApp();
        real = CameraMount.at(5, 0.5, 9).yawLeft(-11).pitchUp(27).rollClockwise(2);
        start(unmeasured());
        driveAround();
        driveAround();
        assertFound(mount());
        assertFound(saved());
        assertKnowsItsPlace(1.5);
        assertNull(robot.cameraProblem());
    }

    private double noticed; // when the robot no longer used its camera, in seconds after START
    private String says;

    /** Waits for the moment when the robot notices that somebody has moved its camera. */
    private void waitsForThat(Runnable then) {
        double began = hardware.sim.seconds();
        noticed = Double.NaN;
        watch = () -> {
            if (!Double.isNaN(noticed) || mount().measured) return;
            noticed = hardware.sim.seconds() - began;
            says = robot.cameraProblem();
            if (saved() != null) assertFound(saved()); // the next program must not begin with what was wrong
            then.run();
        };
    }

    /** From the moment on when it notices, it goes by nothing that this camera has said. Here that means that it knows nothing until it has found it again. */
    @Test
    public void doesNotUseACameraThatSomebodyHasMoved() {
        start(unmeasured());
        driveAround();
        robot.close();

        TestRobot.restartApp();
        real = CameraMount.at(5, 0.5, 9).yawLeft(-11).pitchUp(27).rollClockwise(2);
        start(unmeasured());
        assertTrue(mount().measured);
        waitsForThat(() -> {
            assertTrue(robot.drive.isLost());
            assertNull(robot.cameraFound());
        });
        driveAround();
        driveAround();
        assertEquals("Somebody has moved \"camera\" since the robot has found out where it sits. It finds that out again while it drives around and turns a"
            + " little with AprilTags in view.", says);
        assertTrue("it has noticed that only after " + noticed + " s", noticed < 6);
        assertFound(mount());
        assertKnowsItsPlace(1.5);
    }

    /** An autonomous knows where it began, so it goes on by its odometry. */
    @Test
    public void anAutonomousGoesOnByItsOdometryIfSomebodyHasMovedTheCamera() {
        start(unmeasured());
        driveAround();
        robot.close();

        TestRobot.restartApp();
        hardware.place(START);
        real = CameraMount.at(5, 0.5, 9).yawLeft(-11).pitchUp(27).rollClockwise(2);
        waitsForThat(() -> {
            assertFalse(robot.drive.isLost());
            assertKnowsItsPlace(1.5);
        });
        runAuto();
        assertTrue("it has noticed that only after " + noticed + " s", noticed < 8);
        assertKnowsItsPlace(1.5);
        assertFound(saved());
    }

    /** In the middle of a match another robot hits the camera's holder. From then on it looks somewhere else. */
    private void bump(CameraMount to) {
        real = to;
        hardware.cameras().get(hardware.cameras().size() - 1).bump(to); // the one of this program
    }

    @Test
    public void noticesInDriverControlThatTheCameraWasBumped() {
        start(unmeasured());
        driveAround();
        driveAround();
        assertFound(mount());
        bump(CameraMount.at(5.6, -0.4, 9.6).yawLeft(-7).pitchUp(30).rollClockwise(1));
        double[] last = {hardware.sim.seconds()}, wrong = new double[1];
        waitsForThat(() -> assertFalse("it goes on from where it was", robot.drive.isLost()));
        Runnable notices = watch;
        watch = () -> {
            notices.run();
            if (robot.pose().distanceTo(hardware.truePose()) > 4) wrong[0] += hardware.sim.seconds() - last[0];
            last[0] = hardware.sim.seconds();
        };
        driveAround();
        driveAround();
        driveAround();
        assertTrue("it has noticed that only after " + noticed + " s", noticed < 8);
        assertTrue("for " + wrong[0] + " s it believed that it was more than 4 in elsewhere", wrong[0] < 1);
        assertFound(mount());
        assertFound(saved());
        assertKnowsItsPlace(1.5);
    }

    @Test
    public void anAutonomousGoesOnIfTheCameraIsBumped() {
        start(unmeasured());
        driveAround();
        driveAround();
        robot.close();

        TestRobot.restartApp();
        hardware.place(START);
        double[] most = new double[1];
        boolean[] bumped = new boolean[1];
        double begins = hardware.sim.seconds() + 1;
        watch = () -> {
            most[0] = Math.max(most[0], robot.pose().distanceTo(hardware.truePose()));
            if (bumped[0] || hardware.sim.seconds() < begins + 3) return;
            bumped[0] = true;
            bump(CameraMount.at(5.6, -0.4, 9.6).yawLeft(-7).pitchUp(30).rollClockwise(1));
        };
        runAuto();
        assertTrue("it believed that it was " + most[0] + " in elsewhere", most[0] < 2);
        assertFalse("it uses a camera again that it has found only in this program", mount().measured);
        assertKnowsItsPlace(1.5);
        assertFound(saved());
    }

    /** Somebody lifts the robot and puts it down elsewhere, such as after it got stuck in practice. The odometry doesn't notice. */
    @Test
    public void findsItsPlaceAgainAfterSomebodyHasCarriedIt() {
        start(unmeasured());
        driveAround();
        assertKnowsItsPlace(1.5);
        drive(2);
        Pose from = hardware.truePose();
        for (int i = 1; i <= 200; i++) { // in two seconds, and it turns by half a turn on the way
            double f = i / 200.0;
            hardware.carry(new Pose(from.x + f * (-50 - from.x), from.y + f * (-20 - from.y), from.heading + f * Math.toRadians(-160)));
            drive(0.010);
        }
        drive(1);
        driveTo(-52, 20, 10);
        driveTo(-44, -14, -12);
        assertKnowsItsPlace(2);
        assertFound(mount());
        assertFound(saved());
    }

    @Test
    public void onlyLearnsIfTheProgramDoesNotUseCameras() {
        start(unmeasured());
        robot.drive.useCameras(false);
        driveAround();
        assertFound(saved());
        assertFalse(mount().measured);
        assertEquals(0, robot.drive.localization().accepted());
        assertTrue(robot.drive.localization().isGuess());
        assertEquals("", robot.drive.untilItKnows());
    }

    /** Auto Tune and the other programs for tuning have something else to do. */
    @Test
    public void doesNotLookInProgramsThatDoNotAsk() {
        robot = unmeasured();
        hardware.cameraAt = real;
        robot.connect(hardware);
        Biobuzz.lean(hardware.field, true, false);
        robot.started(false);
        robot.drive.setPose(START);
        for (double[] to : new double[][] {{54, -34, 130}, {44, -8, 180}, {56, 30, 225}, {46, 0, 165}}) {
            robot.run(robot.drive.goTo(to[0], to[1], to[2]));
            for (int i = 0; i < 250; i++) {
                robot.loop();
                hardware.advance(0.010);
            }
        }
        assertTrue(robot.drive.tagsInView() > 0);
        assertNull(saved());
        assertFalse(mount().measured);
    }

    /** A dry run must not change anything that the robot has saved, and its wheels don't turn, so there is nothing to learn. */
    @Test
    public void doesNotLookInADryRun() {
        RobotHardware dry = (RobotHardware) Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[] {RobotHardware.class},
                (proxy, method, args) -> method.getName().equals("remembers") ? false : method.invoke(hardware, args));
        robot = unmeasured();
        hardware.cameraAt = real;
        driving = new Driving(robot);
        robot.connect(dry);
        driving.prepare();
        driving.tickBeforeStart();
        driving.startPressed();
        driveAround();
        assertNull(saved());
        assertFalse(mount().measured);
    }

    /** Whoever writes numbers into Robot.java wants these. */
    @Test
    public void numbersInTheCodeCount() {
        CameraMount written = CameraMount.at(5.5, 0, 9).pitchUp(38);
        start(new TestRobot(false, written));
        driveAround();
        assertSame(written, mount());
        assertNull(saved());
        robot.close();

        start(unmeasured());
        driveAround();
        assertFound(saved());
        robot.close();

        start(new TestRobot(false, written));
        assertEquals(written.toString(), mount().toString());
        assertEquals(0, mount().inchesWithin, 0);
    }

    /** What the FTC SDK knows nothing about shows everything too near or too far. */
    @Test
    public void findsOutWhatTheLensIsLike() {
        start(unmeasured());
        hardware.cameras().get(0).knowsLens = false;
        hardware.cameras().get(0).nearer = 0.3;
        driveAround();
        driveAround();
        assertFound(mount());
        assertEquals(1.3, 1 + mount().stretch, 0.04);
        assertKnowsItsPlace(1.5);
        assertNull(robot.cameraProblem());
    }

    @Test
    public void theLogSaysWhereItHasFoundIt() {
        hardware.logs = new MemoryLogs(2);
        start(unmeasured());
        driveAround();
        robot.close();
        String log = hardware.logs.read(hardware.logs.names().get(0));
        assertTrue(log.contains("camera [] 'camera' CameraMount.at(7.00, 0.00, 9.00).yawLeft(0.0).pitchUp(40.0).rollClockwise(0.0), a guess"));
        int at = log.indexOf("camera found [] 'camera' CameraMount.at(");
        assertTrue(at > 0);
        String found = log.substring(at, log.indexOf(" degrees", at));
        assertTrue(found, found.matches(".*\\), its lens [0-9.]+, to [0-9.]+ in and [0-9.]+"));
    }

    @Test
    public void savesHowExactItIs() {
        CameraMount found = CameraMount.at(6.1, -0.4, 9.3).yawLeft(178).pitchUp(31).rollClockwise(180).stretched(0.02).within(0.73, 0.41);
        RobotCalibration all = TestRobot.tunedOnce().withCamera("Webcam 1", found, CameraMount.unmeasured());
        CameraMount read = RobotCalibration.parse(all.toText()).cameras.get("Webcam 1");
        assertEquals(found.toString(), read.toString());
        assertEquals(0.02, read.stretch, 1e-9);
        assertEquals(0.73, read.inchesWithin, 1e-9);
        assertEquals(0.41, read.degreesWithin, 1e-9);
        assertTrue(read.measured);

        // one that somebody has measured, as in all older files
        RobotCalibration measured = TestRobot.tunedOnce().withCamera("Webcam 1", CameraMount.at(6, 0, 9).pitchUp(30), CameraMount.unmeasured());
        assertFalse(measured.toText(), measured.toText().contains("within"));
        assertEquals(0, RobotCalibration.parse(measured.toText()).cameras.get("Webcam 1").inchesWithin, 0);
    }
}
