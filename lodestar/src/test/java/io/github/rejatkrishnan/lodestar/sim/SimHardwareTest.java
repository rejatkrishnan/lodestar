package io.github.rejatkrishnan.lodestar.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.Odometry;
import org.junit.Test;

/** What the sensors of the simulated robot notice when somebody moves it. */
public class SimHardwareTest {
    private static Odometry odometry(SimHardware world, int which) {
        RobotCalibration tuned = TestRobot.tunedOnce();
        if (which == 0) return world.pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR, tuned);
        if (which == 1) return world.otos("otos", tuned);
        return world.twoWheels("forward", "strafe", OdometryPod.GOBILDA_4_BAR, tuned);
    }

    /** Somebody lifts the robot, carries it 70 inches further and turns it by 100 degrees. Its wheels hang in the air, but its gyro sees each turn. */
    @Test
    public void onlyTheGyroSeesThatSomebodyCarriesIt() {
        for (int which = 0; which < 3; which++) {
            for (boolean carries : new boolean[] {true, false}) { // or it is there at once, as in a program that begins elsewhere
                SimHardware world = new SimHardware(new SimConfig(), 4);
                Odometry odometry = odometry(world, which);
                world.place(Pose.of(10, 20, 170));
                world.advance(1);
                odometry.update();
                Pose before = odometry.pose();
                for (int i = 1; i <= 50; i++) {
                    Pose there = Pose.of(10 + i, 20 - i, Math.IEEEremainder(170 + 2 * i, 360));
                    if (carries) world.carry(there);
                    else world.place(there);
                    world.advance(0.010);
                    odometry.update();
                }
                Pose after = odometry.pose();
                String what = "odometry " + which + " says " + after + " after " + before;
                assertEquals(what, carries ? 100 : 0, after.headingDegrees() - before.headingDegrees(), 1.5);
                assertTrue(what, after.distanceTo(before) < (carries ? 11 : 0.1)); // it takes the turn for one around its wheels
            }
        }
    }
}
