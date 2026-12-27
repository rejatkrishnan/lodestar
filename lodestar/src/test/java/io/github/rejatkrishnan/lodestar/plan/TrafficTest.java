package io.github.rejatkrishnan.lodestar.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Random;
import org.junit.Test;

/** A camera says 20 times a second where it sees other robots. That is never exact, and often only a part of one is in the picture. */
public class TrafficTest {
    private static final double EVERY = 0.05, WALL = 70.67;

    /** A camera that looks to the front, and sees the floor between two distances. */
    private static final class Eyes implements RobotWatcher {
        final List<RobotSighting> now = new ArrayList<>();

        @Override
        public boolean collect(List<RobotSighting> out, Field field) {
            out.addAll(now);
            now.clear();
            return true;
        }

        @Override
        public boolean canSee(double ahead, double left) {
            return ahead > 12 && ahead < 80 && Math.abs(Math.atan2(left, ahead)) < 0.45;
        }
    }

    private final Traffic traffic = new Traffic(Collections.<Obstacle>emptyList(), WALL);
    private final Eyes eyes = new Eyes();
    private final Random random = new Random(3);
    private double time;

    /** The next picture: this robot is here, and the other one's middle is at (x, y). */
    private void sees(Pose here, double x, double y) {
        double dx = x - here.x, dy = y - here.y, c = Math.cos(here.heading), s = Math.sin(here.heading);
        double ahead = dx * c + dy * s, left = dy * c - dx * s, range = Math.hypot(ahead, left), near = (range - 9) / range;
        double off = 0.4 + 0.0008 * range * range;
        eyes.now.add(new RobotSighting(time, ahead * near + off * random.nextGaussian(), left * near + 0.02 * range * random.nextGaussian(), 16));
        look(here);
    }

    private void look(Pose here) {
        traffic.look(Collections.<RobotWatcher>singletonList(eyes), time, here);
        time += EVERY;
    }

    private Traffic.Other only() {
        assertEquals("robots on the field", 1, traffic.others().size());
        return traffic.others().get(0);
    }

    @Test
    public void aParkedRobotStandsStill() {
        for (int i = 0; i < 30; i++) sees(Pose.of(-60 + 2 * i, 0, 0), 55 - 1e-3 * i, 10);
        Traffic.Other o = only();
        assertTrue("its speed: " + o.vx + ", " + o.vy, o.still());
        assertEquals(55, o.x, 3);
        assertEquals(10, o.y, 3);
    }

    @Test
    public void knowsHowFastTheOtherOneIs() {
        double ahead = 0, left = 0;
        for (int i = 0; i < 25; i++) {
            sees(Pose.of(-30, 0, 0), 20, -22 + 40 * EVERY * i);
            if (i < 10) continue;
            Traffic.Other o = only();
            ahead += o.vx / 15;
            left += o.vy / 15;
            assertTrue("in/s: " + o.vx + ", " + o.vy, Math.hypot(o.vx, o.vy - 40) < 30);
        }
        assertEquals("in/s to the front", 0, ahead, 10);
        assertEquals("in/s to the left", 40, left, 10);
        Traffic.Other o = only();
        assertTrue(!o.still());
        double later = o.yIn(time, 0.5) - o.y;
        assertTrue("half a second later it is " + later + " in further", later > 8 && later < 30);
    }

    /** Close by, the camera only sees the upper part of the other robot. Then nobody knows how far away it is. */
    @Test
    public void oneThatIsTooNearToSeeItsFloorIsBetweenTheTwo() {
        Pose here = Pose.of(0, 0, 0);
        for (int i = 0; i < 20; i++) {
            eyes.now.add(new RobotSighting(time, 18, 2, 16, true, false, false));
            look(here);
        }
        Traffic.Other o = only();
        assertTrue("it is " + o.x + " in ahead", o.x > 13 && o.x < 28);
        // This robot goes up to it. The camera still sees it in the same direction, and it never gets to where this robot is.
        for (int i = 0; i < 20; i++) {
            eyes.now.add(new RobotSighting(time, 18, 0.5, 16, true, false, false));
            look(Pose.of(Math.min(8, 0.5 * i), 0, 0));
        }
        o = only();
        assertTrue("it is " + (o.x - 8) + " in away", o.x - 8 > 13);
    }

    /** Only the left third of a robot is in the picture, at its right edge. So its middle is further to the right. */
    @Test
    public void whereTheRestOfItIs() {
        for (int i = 0; i < 20; i++) {
            eyes.now.add(new RobotSighting(time, 40, -15, 6, false, false, true));
            look(Pose.of(-50, 20, 0));
        }
        Traffic.Other o = only();
        assertTrue("it is at " + o.y, o.y < 20 - 15 - 4 && o.y > 20 - 15 - 14);
    }

    @Test
    public void oneThatHasLeftIsForgotten() {
        for (int i = 0; i < 10; i++) sees(Pose.of(-30, 0, 0), 20, 0);
        assertEquals(1, traffic.others().size());
        for (int i = 0; i < 10; i++) look(Pose.of(-30, 0, 0));
        assertEquals("robots on the field, once the camera sees nobody there", 0, traffic.others().size());
    }

    @Test
    public void oneBehindTheCameraIsRememberedForAWhile() {
        for (int i = 0; i < 10; i++) sees(Pose.of(-30, 0, 0), 20, 0);
        for (int i = 0; i < 40; i++) look(Pose.of(-30, 0, 180));
        assertEquals("robots on the field, 2 seconds later", 1, traffic.others().size());
        for (int i = 0; i < 140; i++) look(Pose.of(-30, 0, 180));
        assertEquals("robots on the field, 9 seconds later", 0, traffic.others().size());
    }
}
