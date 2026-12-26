package io.github.rejatkrishnan.lodestar.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.Odometry;
import io.github.rejatkrishnan.lodestar.mechanism.PositionMotor;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import java.util.Arrays;
import java.util.List;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import org.junit.Test;

/** In the simulator, an OpMode that a team has written in its own way runs on a thread of its own, and another one moves the world. */
public class SharedTest {
    private static final Pose START = Pose.of(-60, -20, 0);
    private static final Path OUT = Path.from(START).lineTo(-10, -20).curveTo(10, -20, 10, 0).lineTo(10, 20).turnTo(90).build();

    private enum Kind { PINPOINT, OTOS, TWO_WHEELS, THREE_WHEELS, DRIVE_ENCODERS }

    private static final class Robot extends LodestarRobot {
        final PositionMotor lift = add(PositionMotor.lift("lift").ticksPerUnit(100).limits(0, 30));

        Robot(Kind kind) {
            motors("fl", "fr", "bl", "br");
            if (kind == Kind.PINPOINT) pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            else if (kind == Kind.OTOS) otos("sensor_otos");
            else if (kind == Kind.TWO_WHEELS) twoWheels("forward", "strafe", OdometryPod.GOBILDA_4_BAR);
            else if (kind == Kind.THREE_WHEELS) threeWheels("left", "right", "strafe", OdometryPod.GOBILDA_4_BAR);
            else driveEncoders();
            webcam("camera", CameraMount.at(7, 0, 9).pitchUp(35));
            game(new Biobuzz());
            hideDashboard();
        }
    }

    /** Where the robot really is at the end, and its lift. */
    private static String drive(Kind kind, RobotCalibration tuning, boolean shared) {
        TestRobot.restartApp();
        SimHardware hardware = new SimHardware(new SimConfig(), 5);
        hardware.saveCalibration(tuning);
        hardware.place(START);
        Robot robot = new Robot(kind);
        robot.connect(shared ? hardware.shared() : hardware);
        hardware.matchMechanisms(robot);
        robot.drive.setPose(START);
        while (!robot.loopBeforeStart(true)) hardware.advance(0.010);
        robot.started(false);
        robot.run(robot.drive.follow(OUT));
        robot.run(robot.lift.to(20));
        for (int i = 0; i < 400; i++) {
            robot.loop();
            hardware.advance(0.010);
        }
        Pose is = hardware.truePose();
        assertEquals(kind.toString(), 0, is.distanceTo(OUT.end()), 3);
        return is.x + " " + is.y + " " + is.heading + " " + hardware.simMotor("lift").truePosition() + " " + robot.problems();
    }

    @Test
    public void robotDrivesAsBefore() {
        for (Kind kind : Kind.values()) {
            RobotCalibration tuning = TestRobot.tune(new Robot(kind), new SimHardware(new SimConfig(), 1)).result();
            assertEquals(kind.toString(), drive(kind, tuning, false), drive(kind, tuning, true));
        }
    }

    @Test
    public void everyPartWaitsForItsTurn() throws InterruptedException {
        SimHardware hardware = new SimHardware(new SimConfig(), 1);
        RobotHardware shared = hardware.shared();
        RobotCalibration untuned = RobotCalibration.untuned();
        String[] motors = {"fl", "fr", "bl", "br"};
        Odometry wheels = shared.driveEncoders(motors, untuned), pinpoint = shared.pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR, untuned);
        List<Runnable> uses = Arrays.asList(shared.clock()::seconds, shared.gyro()::getAsDouble, shared.level()::lean, shared.motor("lift")::ticks,
                () -> shared.servo("claw").setPosition(1), () -> shared.drivetrain(motors, new boolean[4]).setPowers(1, 1, 1, 1),
                shared.driveTicks(motors)[2]::getAsDouble, wheels::update, pinpoint::update, pinpoint.wheels()[0]::getAsDouble, shared::truePose);
        for (Runnable use : uses) {
            CountDownLatch done = new CountDownLatch(1);
            synchronized (hardware) {
                Thread other = new Thread(() -> {
                    use.run();
                    done.countDown();
                });
                other.setDaemon(true);
                other.start();
                assertFalse("number " + uses.indexOf(use) + " did not wait", done.await(20, TimeUnit.MILLISECONDS));
            }
            assertTrue(done.await(5, TimeUnit.SECONDS));
        }
    }
}
