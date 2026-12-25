package io.github.rejatkrishnan.lodestar.ftc;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.Gamepad;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.control.PathFollower;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.PodCalibration;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.junit.Test;

/** People put the robot in place and load it between INIT and START. That must not spoil its gyro or its position. */
public class BeforeStartTest {
    private static final Pose START = Pose.of(-60, -20, 0);
    private static final double LOOP = 0.010;

    private SimHardware hardware;
    private long day = 3; // every one brings other chances

    /** Instead of a number of wheels. Both have a gyro of their own that can calibrate again. */
    private static final int PINPOINT = 0, OTOS = 1;
    private static final int[] BOTH = {PINPOINT, OTOS};

    private static final class Kind extends LodestarRobot {
        Kind(int wheels) {
            motors("fl", "fr", "bl", "br");
            if (wheels == OTOS) otos("sensor_otos");
            else if (wheels == 2) twoWheels("forward", "strafe", OdometryPod.GOBILDA_4_BAR);
            else if (wheels == 3) threeWheels("left", "right", "strafe", OdometryPod.GOBILDA_4_BAR);
            else pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            hideDashboard();
        }
    }

    /** Drives across the field and back twice, with a stop at each end. */
    private static final class Auto extends LodestarAuto {
        final LodestarRobot robot;
        double stops = 2.5; // seconds
        boolean ownCodeTooEarly;
        Runnable ownCode = () -> {};

        Auto(int wheels) {
            robot = use(new Kind(wheels));
        }

        @Override
        protected Pose startPose() {
            return START;
        }

        @Override
        protected Command plan() {
            Path out = Path.from(START).lineTo(40, -20).turnTo(90).build();
            Path back = Path.from(out.end()).lineTo(-60, -20).turnTo(0).build();
            Command[] all = new Command[8];
            for (int i = 0; i < 4; i++) {
                all[2 * i] = robot.drive.follow(i % 2 == 0 ? out : back);
                all[2 * i + 1] = waitSeconds(stops);
            }
            return sequence(all);
        }

        @Override
        protected void everyLoop() {
            ownCodeTooEarly |= robot.isCalibrating(); // it could start a motor
            ownCode.run();
        }
    }

    private static final class Driving extends LodestarTeleOp {
        final LodestarRobot robot;

        Driving(int wheels) {
            robot = use(new Kind(wheels));
        }

        @Override
        protected void bindings() {}
    }

    /** The drivers can make it wait, for example for their alliance partner. */
    private static final class Waiting extends LodestarAuto {
        final LodestarRobot robot = use(new Kind(2));
        double delay;
        int asked, shown;

        @Override
        protected Pose startPose() {
            return START;
        }

        @Override
        protected void beforeStart(Telemetry telemetry) {
            asked++;
            if (gamepad1.dpadUpWasPressed()) delay++;
            if (gamepad1.dpadDownWasPressed()) delay--;
        }

        @Override
        protected Command plan() {
            return sequence(waitSeconds(() -> delay), robot.drive.goTo(-40, -20, 0));
        }

        @Override
        protected void show(Telemetry telemetry) {
            shown++;
        }
    }

    /** Presses INIT. With a Pinpoint or an OTOS, somebody touches the robot in that moment. */
    private <O extends LodestarOpMode> O init(O opMode, int wheels) {
        hardware = new SimHardware(new SimConfig(), day);
        RobotCalibration tuned = wheels == OTOS ? TestRobot.tunedWithOtos() : TestRobot.tunedOnce();
        PodCalibration pods = wheels == 3 ? new PodCalibration(3.2, -5.6, -4.1, false, false, false) : tuned.pods;
        hardware.saveCalibration(tuned.withDrive(tuned.motorReversed, pods, tuned.model));
        hardware.place(START);
        opMode.robot().connect(hardware);
        if (wheels == PINPOINT || wheels == OTOS) hardware.spoilGyro(0.4);
        opMode.prepare();
        return opMode;
    }

    /** Waits before START for some seconds, and returns how long the robot was ready. */
    private double ready(LodestarOpMode opMode, double seconds) {
        double ready = 0;
        for (double t = 0; t < seconds; t += LOOP) {
            if (opMode.tickBeforeStart()) ready += LOOP;
            hardware.advance(LOOP);
        }
        return ready;
    }

    /** Runs the whole autonomous on a robot that a flywheel shakes, and returns how long it took to set off. */
    private double drive(Auto auto) {
        auto.startPressed();
        double began = hardware.sim.seconds(), left = Double.NaN;
        while (Double.isNaN(left) || !auto.isFinished()) {
            if (!auto.robot.isCalibrating()) hardware.hum(1); // no flywheel starts before that
            auto.tick();
            hardware.advance(LOOP);
            double now = hardware.sim.seconds() - began;
            if (Double.isNaN(left) && hardware.sim.truePose().distanceTo(START) > 0.05) left = now;
            assertTrue("took too long", now < 30);
        }
        return left;
    }

    private void endsWhereItShould(double inches, double degrees) {
        assertEquals(0, hardware.sim.truePose().distanceTo(START), inches);
        assertEquals(0, hardware.sim.truePose().headingErrorDegrees(START), degrees);
    }

    @Test
    public void waitsUntilNobodyTouchesTheRobot() {
        for (int wheels : BOTH) {
            Auto auto = init(new Auto(wheels), wheels);
            hardware.shake(3);
            assertEquals("ready with hands on it", 0, ready(auto, 3.7), 0);
            hardware.shake(1); // again, just when the gyro calibrates
            assertEquals("ready with hands on it", 0, ready(auto, 1.7), 0);
            assertTrue("never ready", ready(auto, 1.6) > 0.4);
            assertTrue("it waited for nothing", drive(auto) < 0.15);
            endsWhereItShould(0.8, 0.6);
        }
    }

    @Test
    public void theDriversCanChooseSomethingBeforeStart() {
        Waiting auto = init(new Waiting(), 2);
        auto.gamepad1 = new Gamepad();
        for (int i = 0; i < 4; i++) {
            Gamepad pressed = new Gamepad();
            pressed.dpad_up = i < 3;
            pressed.dpad_down = i == 3;
            auto.gamepad1.fromByteArray(pressed.toByteArray());
            ready(auto, 0.3);
            auto.gamepad1.fromByteArray(new Gamepad().toByteArray());
            ready(auto, 0.3);
        }
        assertEquals("asked ten times a second", 24, auto.asked, 2);
        assertEquals(2, auto.delay, 0);
        assertEquals("shown too early", 0, auto.shown);
        auto.startPressed();
        double began = hardware.sim.seconds();
        int before = auto.asked;
        while (hardware.sim.truePose().distanceTo(START) < 0.05) {
            auto.tick();
            hardware.advance(LOOP);
            assertTrue("never left", hardware.sim.seconds() - began < 5);
        }
        assertEquals(2.1, hardware.sim.seconds() - began, 0.15);
        assertEquals("asked too late", before, auto.asked);
        assertTrue(auto.shown > 15);
    }

    @Test
    public void calibratesAtStartIfItCouldNotBefore() {
        for (int wheels : BOTH) {
            Auto auto = init(new Auto(wheels), wheels);
            hardware.shake(5);
            assertEquals(0, ready(auto, 5), 0);
            hardware.shake(0);
            double left = drive(auto), takes = wheels == OTOS ? 0.6 : 0.25;
            assertTrue("set off after " + left + " s", left > takes && left < takes + 0.2);
            assertFalse(auto.ownCodeTooEarly);
            endsWhereItShould(0.8, 0.6);
        }
    }

    /** Whatever happened before, the match starts where the program says. */
    @Test
    public void standsWhereItWasPut() {
        for (int wheels : new int[] {PINPOINT, OTOS, 2, 3}) {
            Auto auto = init(new Auto(wheels), wheels);
            assertTrue("never ready", ready(auto, 2.3) > 0.4);
            hardware.sim.bump(15, 10, 1);
            assertTrue("a push went unnoticed", ready(auto, 0.6) < 0.2);
            assertTrue(auto.robot.pose().distanceTo(START) > 0.3);
            hardware.place(START); // carried back through the air
            hardware.shake(0.2);
            assertTrue("never ready again", ready(auto, 2.3) > 0.4);
            assertEquals(0, auto.robot.pose().distanceTo(START), 0.1);
            assertEquals(0, auto.robot.pose().headingErrorDegrees(START), 0.1);
        }
    }

    /**
     * Nobody noticed that the calibration went wrong. The odometry does, at the first stop, and by then the heading is a
     * degree off.
     */
    @Test
    public void noticesAWrongGyroWhileItDrives() {
        for (int wheels : BOTH) {
            Auto auto = init(new Auto(wheels), wheels);
            assertTrue(ready(auto, 2.3) > 0.4);
            hardware.spoilGyro(0.3); // 5 degrees by the end
            drive(auto);
            endsWhereItShould(0.8, 0.6);
        }
    }

    /** Most programs only stop for a moment. If one stop is too short to be sure, several of them have to do. */
    @Test
    public void noticesAWrongGyroAtShortStops() {
        for (double wrong : new double[] {0.8, -0.8, 0.5, -0.5, 0.25, -0.25}) {
            for (day = 1; day <= 3; day++) {
                Auto auto = new Auto(PINPOINT);
                auto.stops = 0.6;
                init(auto, PINPOINT);
                assertTrue(ready(auto, 2) > 0.4);
                hardware.spoilGyro(wrong); // 3 to 10 degrees by the end
                drive(auto);
                endsWhereItShould(1, 1.2);
            }
        }
    }

    /** An OTOS does not hide that its gyro creeps, so the robot already knows it when START comes. */
    @Test
    public void seesAWrongGyroBeforeStart() {
        for (double wrong : new double[] {0.8, -0.8, 0.25, -0.25}) {
            for (day = 1; day <= 3; day++) {
                Auto auto = new Auto(OTOS);
                auto.stops = 0.6;
                init(auto, OTOS);
                for (int i = 0; !auto.tickBeforeStart(); i++) {
                    assertTrue("never ready", i < 400);
                    if (auto.robot.isCalibrating()) hardware.spoilGyro(wrong); // this calibration goes wrong
                    hardware.advance(LOOP);
                }
                drive(auto);
                endsWhereItShould(0.8, 0.6);
            }
        }
    }

    /** A heading that only creeps is no reason to turn the robot. It would never stand still. */
    @Test
    public void staysPutWhenOnlyItsGyroCreeps() {
        for (int wheels : BOTH) {
            Auto auto = init(new Auto(wheels), wheels);
            assertTrue(ready(auto, 2.3) > 0.4);
            hardware.spoilGyro(0.8); // 2 degrees at every stop
            double[] stop = {0, 0, 0}; // how long it lasts so far, how the robot stood after a while, and how far it turned since
            auto.ownCode = () -> {
                boolean stands = auto.robot.drive.follower().mode() == PathFollower.Mode.HOLD;
                stop[0] = stands ? stop[0] + LOOP : 0;
                double heading = hardware.sim.truePose().heading;
                if (stop[0] < 0.4) stop[1] = heading;
                else stop[2] = Math.max(stop[2], Math.abs(heading - stop[1]));
            };
            drive(auto);
            assertEquals("degrees", 0, Math.toDegrees(stop[2]), 0.05);
        }
    }

    /** What a camera or the program has put right must not be put right a second time. */
    @Test
    public void correctsAWrongGyroOnlyOnce() {
        for (int wheels : BOTH) {
            Auto auto = init(new Auto(wheels), wheels);
            assertTrue(ready(auto, 2.3) > 0.4);
            hardware.spoilGyro(0.3);
            boolean[] done = {false};
            auto.ownCode = () -> {
                Pose real = hardware.sim.truePose();
                if (done[0] || real.distanceTo(START) < 99.5) return; // at the first stop, before the gyro has been looked at
                done[0] = true;
                auto.robot.drive.setPose(real);
            };
            drive(auto);
            assertTrue(done[0]);
            endsWhereItShould(0.8, 0.6);
        }
    }

    /** Two wheels use the hub's gyro. It cannot be told to calibrate again, but it can be watched. */
    @Test
    public void learnsHowTheHubsGyroCreeps() {
        for (double creep : new double[] {0, 0.3, -0.3}) {
            Auto auto = init(new Auto(2), 2);
            hardware.pods.gyroDrift = Math.toRadians(creep);
            assertTrue("never ready", ready(auto, 3) > 0.4);
            assertEquals(0, auto.robot.pose().headingErrorDegrees(START), 0.1);
            drive(auto);
            endsWhereItShould(1, 0.5);
        }
    }

    @Test
    public void noticesWhenTheHubsGyroStartsToCreep() {
        Auto auto = init(new Auto(2), 2);
        assertTrue(ready(auto, 2) > 0.4);
        hardware.pods.gyroDrift = Math.toRadians(0.3);
        drive(auto);
        endsWhereItShould(1.2, 1);
    }

    @Test
    public void driverControlKeepsItsPosition() {
        for (int wheels : BOTH) {
            Driving driving = init(new Driving(wheels), wheels);
            driving.robot.drive.setPose(START);
            assertTrue("never ready", ready(driving, 2.3) > 0.4);
            hardware.sim.bump(15, 10, 1);
            ready(driving, 2.3);
            Pose real = hardware.sim.truePose();
            assertTrue(real.distanceTo(START) > 0.5);
            assertEquals("it forgot the push", 0, driving.robot.pose().distanceTo(real), 0.2);
            driving.startPressed();
            driving.tick();
            assertFalse(driving.robot.isCalibrating());
            assertEquals(0, driving.robot.pose().distanceTo(real), 0.2);
        }
    }

    /** Test Drive has people push the robot around before START, to check its position. */
    @Test
    public void doesNotCalibrateBetweenTwoPushes() {
        for (int wheels : BOTH) {
            Driving driving = init(new Driving(wheels), wheels);
            ready(driving, 0.3);
            hardware.sim.bump(25, 10, 1);
            for (double t = 0; t < 3; t += LOOP) {
                ready(driving, LOOP);
                assertFalse("it would miss a part of the next push", driving.robot.isCalibrating());
            }
        }
    }
}
