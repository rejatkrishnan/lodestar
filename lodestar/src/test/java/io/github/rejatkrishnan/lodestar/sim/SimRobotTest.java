package io.github.rejatkrishnan.lodestar.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import java.util.List;
import org.junit.Test;

public class SimRobotTest {
    /** Those that somebody puts on the field in the simulator go everywhere for as long as anybody watches, but through nothing. */
    @Test
    public void aCrowdDrivesAround() {
        List<Obstacle> field = new Biobuzz().obstacles();
        for (int seed = 1; seed <= 5; seed++) {
            SimHardware hardware = new SimHardware(new SimConfig(), seed);
            hardware.place(Pose.of(0, 0, 90));
            hardware.crowd(3, field, 18, 18);
            assertEquals(3, hardware.others.size());
            double[] x = new double[3], y = new double[3], since = new double[3], left = new double[3], right = new double[3];
            for (double t = 0; t < 180; t += 0.1) {
                double[] fromX = new double[3], fromY = new double[3], fast = new double[3];
                for (int i = 0; i < 3; i++) {
                    fromX[i] = hardware.others.get(i).x;
                    fromY[i] = hardware.others.get(i).y;
                }
                for (int j = 0; j < 10; j++) {
                    hardware.advance(0.01);
                    for (int i = 0; i < 3; i++) fast[i] += Math.hypot(hardware.others.get(i).vx, hardware.others.get(i).vy) / 10;
                }
                for (int i = 0; i < 3; i++) {
                    double way = Math.hypot(hardware.others.get(i).x - fromX[i], hardware.others.get(i).y - fromY[i]);
                    assertTrue("it says " + fast[i] + " in/s, but something holds it", way > 0.1 * fast[i] / 2 - 0.3);
                }
                for (int i = 0; i < 3; i++) {
                    SimRobot o = hardware.others.get(i);
                    if (t < 0.05) assertTrue("it begins right beside this robot", Math.hypot(o.x, o.y) > 30);
                    for (Obstacle each : field) assertTrue(each.name + " is in the way", each.distanceTo(o.x, o.y) > SimRobot.RADIUS - 0.5);
                    for (SimRobot p : hardware.others) {
                        assertTrue("two at the same place", o == p || Math.hypot(o.x - p.x, o.y - p.y) > 2 * SimRobot.RADIUS - 0.5);
                    }
                    if (Math.hypot(o.x - x[i], o.y - y[i]) > 6) {
                        x[i] = o.x;
                        y[i] = o.y;
                        since[i] = t;
                    }
                    assertTrue("robot " + i + " of field " + seed + " is stuck", t - since[i] < 60);
                    left[i] = Math.min(left[i], o.x);
                    right[i] = Math.max(right[i], o.x);
                }
            }
            for (int i = 0; i < 3; i++) assertTrue("robot " + i + " stays on one side", left[i] < -20 && right[i] > 20);
        }
    }

    /** Somebody who sees it touch their robot would look for the mistake there. */
    @Test
    public void itBrakesForTheOneBeingTested() {
        for (int seed = 1; seed <= 5; seed++) {
            SimHardware hardware = new SimHardware(new SimConfig(), seed);
            hardware.place(Pose.of(40, -40, 30));
            hardware.crowd(1, new Biobuzz().obstacles(), 18, 18);
            for (double t = 0; t < 180; t += 0.1) hardware.advance(0.1);
            assertEquals(0, hardware.others.get(0).hits);
        }
    }
}
