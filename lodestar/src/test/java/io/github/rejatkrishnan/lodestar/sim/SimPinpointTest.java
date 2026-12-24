package io.github.rejatkrishnan.lodestar.sim;

import static org.junit.Assert.assertEquals;

import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.control.Drivetrain;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.Odometry;
import org.junit.Test;

public class SimPinpointTest {
    /**
     * A robot that drives as fast as its Pinpoint says gets as far as its Pinpoint says. Real ones agree to a thousandth. The time
     * between two readings is no whole number of the simulator's steps.
     */
    @Test
    public void itsSpeedsAgreeWithTheWay() {
        for (double loop : new double[] {0.0053, 0.0098, 0.0107, 0.012, 0.0251}) {
            SimHardware world = new SimHardware(new SimConfig(), 4);
            Drivetrain wheels = world.drivetrain(new String[] {"fl", "fr", "bl", "br"}, world.motorsBackward);
            Odometry pinpoint = world.pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR, TestRobot.tunedOnce());
            world.place(Pose.ZERO);
            wheels.setPowers(0.7, 0.7, 0.7, 0.7);
            world.advance(1);
            pinpoint.update();
            double from = pinpoint.pose().x, way = 0, seconds = 0;
            while (seconds < 1.5) {
                double before = pinpoint.velocity().vx;
                world.advance(loop);
                pinpoint.update();
                way += loop * (before + pinpoint.velocity().vx) / 2;
                seconds += loop;
            }
            assertEquals("loops of " + loop + " s", 1, way / (pinpoint.pose().x - from), 0.008);
        }
    }
}
