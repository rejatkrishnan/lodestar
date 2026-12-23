package io.github.rejatkrishnan.lodestar.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Random;
import org.junit.Test;

public class RouteFinderTest {
    private static final double SIZE = 18;

    private static RouteFinder finder() {
        List<Obstacle> field = new ArrayList<>(new Biobuzz().obstacles());
        field.add(Biobuzz.otherHalf(Alliance.RED));
        return new RouteFinder(SIZE, SIZE, Biobuzz.WALL, 1.5, field, TestRobot.tunedOnce().model, 0.8, 400);
    }

    private static void assertClear(RouteFinder.Route r, List<Obstacle> all) {
        for (int i = 0; i <= 400; i++) {
            Pose p = r.path.poseAt(i / 400.0);
            for (Obstacle o : all) assertFalse(o + " touched at " + p, o.touches(p, SIZE, SIZE, -0.7));
        }
    }

    @Test
    public void goesAroundTheHive() {
        RouteFinder f = finder();
        Pose from = Pose.of(44, -12.75, 180), to = Pose.of(-44, -12.75, 0);
        RouteFinder.Route r = f.find(from, to, Collections.emptyList(), 12.5);
        assertNotNull(r);
        assertClear(r, f.fixed());
        assertEquals(0, r.path.end().distanceTo(to), 0.01);
        assertTrue("took " + r.seconds, r.seconds < 4);
    }

    @Test
    public void goesAroundARobotOnTheWay() {
        RouteFinder f = finder();
        Pose from = Pose.of(44, -12.75, 180), to = Pose.of(-44, -12.75, 0);
        List<Obstacle> robot = Arrays.asList(Obstacle.circle("robot", 32, -58, Traffic.RADIUS));
        RouteFinder.Route r = f.find(from, to, robot, 12.5);
        assertNotNull(r);
        assertClear(r, f.fixed());
        assertClear(r, robot);
    }

    @Test
    public void saysWhenThereIsNoWay() {
        List<Obstacle> wall = new ArrayList<>();
        for (int y = -70; y <= -24; y += 12) wall.add(Obstacle.circle("robot", 0, y, 9.5));
        assertNull(finder().find(Pose.of(44, -12.75, 180), Pose.of(-44, -12.75, 0), wall, 12.5));
        // And when somebody stands on the goal.
        assertNull(finder().find(Pose.of(44, -40, 180), Pose.of(-44, -40, 0),
                Arrays.asList(Obstacle.circle("robot", -44, -40, 9.5)), 12.5));
    }

    /** Hundreds of random trips, with and without another robot. Nothing may ever be touched. */
    @Test
    public void randomTripsTouchNothing() {
        RouteFinder f = finder();
        Random random = new Random(4);
        int found = 0, tried = 0;
        double slowest = 0;
        while (tried < 300) {
            Pose from = somewhere(random), to = somewhere(random);
            List<Obstacle> others = random.nextBoolean() ? Collections.emptyList()
                    : Arrays.asList(Obstacle.circle("robot", 140 * random.nextDouble() - 70, -70 * random.nextDouble(), 9.5));
            List<Obstacle> all = new ArrayList<>(f.fixed());
            all.addAll(others);
            boolean fair = true;
            for (Obstacle o : all) if (o.touches(from, SIZE, SIZE, 1) || o.touches(to, SIZE, SIZE, 1)) fair = false;
            if (!fair) continue;
            tried++;
            long t = System.nanoTime();
            RouteFinder.Route r = f.find(from, to, others, 12.5);
            slowest = Math.max(slowest, (System.nanoTime() - t) / 1e6);
            if (r == null || r.path == null) continue;
            found++;
            assertClear(r, all);
        }
        System.out.println("found " + found + " of " + tried + ", slowest " + slowest + " ms");
        assertTrue("found only " + found, found > 255);
    }

    private static Pose somewhere(Random r) {
        return Pose.of(110 * r.nextDouble() - 55, -57 * r.nextDouble() - 1, 360 * r.nextDouble() - 180);
    }
}
