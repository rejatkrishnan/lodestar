package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.PodCalibration;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import org.junit.Test;

/**
 * An autonomous is often cut off in the middle of a drive. The robot then rolls on for a few inches while no OpMode runs, and
 * driver control has to know where it ended up.
 */
public class NextOpModeTest {
    private static final PodCalibration THREE = new PodCalibration(3.2, -5.6, -4.1, false, false, false);

    private SimHardware hardware;
    private Pose cutOff; // where the robot really was when its autonomous ended

    /** Instead of a number of wheels. */
    private static final int PINPOINT = 0, OTOS = 1;

    /** A robot with a Pinpoint, with an OTOS, or with this many odometry wheels on a hub. */
    private static LodestarRobot robot(int wheels) {
        return new LodestarRobot() {
            {
                motors("fl", "fr", "bl", "br");
                if (wheels == PINPOINT) pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
                else if (wheels == OTOS) otos("sensor_otos");
                else if (wheels == 2) twoWheels("forward", "strafe", OdometryPod.GOBILDA_4_BAR);
                else threeWheels("left", "right", "strafe", OdometryPod.GOBILDA_4_BAR);
                hideDashboard();
            }
        };
    }

    private void run(LodestarRobot robot, double seconds) {
        double end = hardware.sim.seconds() + seconds;
        while (hardware.sim.seconds() < end) {
            robot.loop();
            hardware.advance(0.010);
        }
    }

    /** Drives, is cut off after a while and rolls out. */
    private void autonomous(int wheels, double seconds) {
        hardware = new SimHardware(new SimConfig(), 40 + wheels);
        RobotCalibration tuned = wheels == OTOS ? TestRobot.tunedWithOtos() : TestRobot.tunedOnce();
        hardware.saveCalibration(wheels == 3 ? tuned.withDrive(tuned.motorReversed, THREE, tuned.model) : tuned);
        LodestarRobot robot = robot(wheels);
        robot.connect(hardware);
        Pose start = Pose.of(-40, -30, 90);
        hardware.place(start);
        run(robot, 0.5);
        robot.drive.setPose(start);
        robot.run(robot.drive.goTo(30, 40, -90));
        run(robot, seconds);
        cutOff = hardware.sim.truePose();
        robot.close();
        hardware.advance(4);
    }

    /** What driver control thinks when it starts. */
    private Pose driverControl(int wheels) {
        LodestarRobot robot = robot(wheels);
        robot.connect(hardware);
        robot.drive.resume(180);
        run(robot, 0.5);
        return robot.pose();
    }

    @Test
    public void driverControlStartsWhereTheRobotReallyIs() {
        for (int wheels : new int[] {PINPOINT, OTOS, 2, 3}) {
            double farthest = 0;
            for (double seconds = 0.3; seconds < 2; seconds += 0.2) {
                autonomous(wheels, seconds);
                Pose truth = hardware.sim.truePose(), pose = driverControl(wheels);
                farthest = Math.max(farthest, truth.distanceTo(cutOff));
                String how = wheels + " wheels, cut off after " + seconds + " s: ";
                assertEquals(how + pose + " instead of " + truth, 0, pose.distanceTo(truth), 0.8);
                assertEquals(how, 0, pose.headingErrorDegrees(truth), 0.8);
            }
            assertTrue("it hardly rolled on", farthest > 6);
        }
    }

    /** Its odometry was without power in between and counts from zero. Then the last position is the best there is. */
    @Test
    public void startsWhereItWasLastSeenIfNothingCounted() {
        for (int wheels : new int[] {PINPOINT, OTOS, 2, 3}) {
            autonomous(wheels, 1);
            hardware.restartOdometry();
            assertEquals(wheels + " wheels", 0, driverControl(wheels).distanceTo(cutOff), 1);
        }
    }
}
