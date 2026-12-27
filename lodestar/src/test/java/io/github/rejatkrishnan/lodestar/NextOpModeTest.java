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
    private boolean onHub; // its wheels are read through the same code as those on a real hub
    private boolean lastOneFails; // the last reading before STOP
    private double silentAtTheEnd; // for so many seconds before STOP, the odometry does not answer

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
        if (onHub && wheels == 2) hardware.expansionHub.plugIn("forward", "strafe");
        if (onHub && wheels == 3) hardware.expansionHub.plugIn("left", "right", "strafe");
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
        if (silentAtTheEnd > 0) {
            hardware.loseOdometry(silentAtTheEnd + 5);
            run(robot, silentAtTheEnd);
        }
        if (lastOneFails) {
            if (onHub) hardware.expansionHub.loseCable(0.01);
            else hardware.loseOdometry(0.01);
            robot.loop();
        }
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
        startsWhereItIs(PINPOINT, OTOS, 2, 3);
    }

    /** A hub answers for all of its encoders at once, so each reading is good for a whole loop. The last one of the autonomous is too old. */
    @Test
    public void asksTheHubAgain() {
        onHub = true;
        startsWhereItIs(2, 3);
    }

    /** STOP may come while a hub is just being read. Then the last reading of the autonomous fails. */
    @Test
    public void theLastReadingMayFail() {
        onHub = lastOneFails = true;
        startsWhereItIs(2, 3);
        onHub = false;
        startsWhereItIs(PINPOINT, OTOS, 2, 3);
    }

    /**
     * The odometry did not answer for the last half second of the autonomous. The drive wheels have counted in the place of a Pinpoint, so
     * whatever that says later about the whole way would count the same inches twice. Nobody has counted in the place of three wheels.
     */
    @Test
    public void countsNothingTwice() {
        silentAtTheEnd = 0.5;
        autonomous(PINPOINT, 0.8);
        hardware.advance(10);
        assertEquals(0, driverControl(PINPOINT).distanceTo(cutOff), 1);
        autonomous(3, 0.8);
        hardware.advance(10);
        assertEquals(0, driverControl(3).distanceTo(hardware.sim.truePose()), 0.8);
    }

    private void startsWhereItIs(int... robots) {
        for (int wheels : robots) {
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
        onHub = true;
        for (int wheels : new int[] {2, 3}) {
            autonomous(wheels, 1);
            hardware.expansionHub.losePower(0.5);
            hardware.advance(1);
            hardware.sim.bump(40, 0, 0); // so its wheels have not counted nothing at all
            hardware.advance(2);
            assertEquals(wheels + " wheels on a hub", 0, driverControl(wheels).distanceTo(cutOff), 1);
        }
    }
}
