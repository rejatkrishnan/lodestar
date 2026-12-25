package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.tuning.TurnCheck;
import org.junit.Test;

public class TurnCheckTest {
    private final SimHardware hardware = new SimHardware(new SimConfig(), 3);
    private final TestRobot robot = new TestRobot(false, false);
    private double stick;

    /** Turns right with the stick, and stops when the robot truly faces its first direction again. */
    private void turnRight(int times) {
        double goal = hardware.sim.truePose().heading - 2 * Math.PI * times;
        for (int i = 0; i < 6000; i++) {
            double left = goal - hardware.sim.truePose().heading;
            stick = Math.abs(left) < 0.003 ? 0 : Math.max(-0.8, Math.min(0.8, left * 0.7 + Math.signum(left) * 0.2));
            robot.loop();
            hardware.advance(0.012);
        }
        assertEquals(goal, hardware.sim.truePose().heading, 0.01);
    }

    private void begin() {
        robot.connect(hardware);
        robot.scheduler().whenIdle(robot.drive, robot.drive.sticks(() -> 0, () -> 0, () -> stick));
        hardware.place(Pose.of(0, 0, 90));
        robot.drive.setPose(Pose.of(0, 0, 90));
    }

    private double headingError() {
        return hardware.sim.truePose().headingErrorDegrees(robot.pose());
    }

    @Test
    public void tenTurnsMakeTheHeadingExact() {
        hardware.pods.gyroScale = 0.004; // it counts 0.4% too much
        hardware.pods.gyroDrift = 0;
        hardware.saveCalibration(TestRobot.tunedOnce());
        begin();
        TurnCheck check = new TurnCheck(robot);
        assertTrue(check.linedUp().startsWith("Turn it ten times"));

        turnRight(10);
        assertEquals(14.4, Math.abs(headingError()), 1);
        assertEquals(-10.04, check.turns(), 0.01);
        String said = check.linedUp();
        assertTrue(said, said.startsWith("Saved."));
        assertEquals(1 / 1.004, robot.calibration().headingScale, 0.0002);
        assertEquals(0, headingError(), 0.7);

        turnRight(10); // the correction works right away
        assertEquals(0, headingError(), 1);

        begin(); // and it is still there the next time
        turnRight(10);
        assertEquals(0, headingError(), 1);
        assertEquals(robot.calibration().headingScale,
                RobotCalibration.parse(robot.calibration().toText()).headingScale, 1e-6);
    }

    /** The Pinpoint had no power for a moment while the robot turned. So nobody knows how far that was. */
    @Test
    public void changesNothingWhenTheOdometryFailed() {
        hardware.saveCalibration(TestRobot.tunedOnce());
        hardware.expansionHub.plugIn("pinpoint");
        begin();
        TurnCheck check = new TurnCheck(robot);
        turnRight(4);
        hardware.expansionHub.losePower(0.1);
        turnRight(6);
        String said = check.linedUp();
        assertTrue(said, said.startsWith("The odometry did not work all the time, so this does not count."));
        assertEquals(1, robot.calibration().headingScale, 0);
        check = new TurnCheck(robot);
        turnRight(10);
        said = check.linedUp();
        assertTrue(said, said.startsWith("Saved."));
    }

    @Test
    public void changesNothingWhenItIsNotLinedUp() {
        hardware.saveCalibration(TestRobot.tunedOnce());
        begin();
        stick = 0.8;
        TurnCheck check = new TurnCheck(robot);
        while (check.turns() < 6.4) {
            robot.loop();
            hardware.advance(0.012);
        }
        assertTrue(check.linedUp().contains("Nothing was changed"));
        assertEquals(1, robot.calibration().headingScale, 0);
    }
}
