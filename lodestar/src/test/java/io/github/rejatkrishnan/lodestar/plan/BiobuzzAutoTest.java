package io.github.rejatkrishnan.lodestar.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.season.BiobuzzPlanner;
import io.github.rejatkrishnan.lodestar.season.BiobuzzPlanner.Place;
import java.util.Arrays;
import org.junit.Test;

public class BiobuzzAutoTest {
    private static final int MATCHES = 16;

    private static AutoTrial.Score[] play(String traffic, boolean seesHive, boolean seesRobots, boolean shoves) {
        AutoTrial.Score[] scores = new AutoTrial.Score[MATCHES];
        for (int i = 0; i < MATCHES; i++) {
            AutoTrial.Match m = new AutoTrial.Match();
            m.seed = 500 + i;
            m.alliance = i % 2 == 0 ? Alliance.RED : Alliance.BLUE;
            m.traffic = traffic;
            m.seesHive = seesHive;
            m.seesRobots = seesRobots;
            m.shoves = shoves;
            scores[i] = AutoTrial.play(m);
            assertTrue("held more than 4", scores[i].mostHeld <= 4);
        }
        return scores;
    }

    private static double average(AutoTrial.Score[] scores) {
        return Arrays.stream(scores).mapToInt(AutoTrial.Score::points).average().orElse(0);
    }

    @Test
    public void tipsTwiceAndParks() {
        AutoTrial.Score[] scores = play("none", true, false, false);
        double points = average(scores);
        System.out.println("alone: " + points + " points");
        assertTrue("only " + points, points > 40);
        for (AutoTrial.Score s : scores) {
            assertEquals("launched at an opening that was down", 0, s.wrongSide);
            assertTrue("went into the other half: " + s.crossed, s.crossed < 1);
        }
    }

    @Test
    public void copesWithRobotsAndShoves() {
        double parked = average(play("parked", true, true, false)), shoved = average(play("none", true, false, true));
        System.out.println("robot in the way: " + parked + ", shoved: " + shoved);
        assertTrue("only " + parked, parked > 34);
        assertTrue("only " + shoved, shoved > 34);
    }

    // ---- The planner by itself --------------------------------------------------------------------------------

    private static double[][] everywhere(double seconds) {
        double[][] t = new double[Place.values().length][Place.values().length];
        for (double[] row : t) Arrays.fill(row, seconds);
        return t;
    }

    @Test
    public void launchesFirstAndParksInTime() {
        BiobuzzPlanner planner = new BiobuzzPlanner(new BiobuzzPlanner.Settings(), everywhere(2), null);
        BiobuzzPlanner.State s = new BiobuzzPlanner.State();
        assertEquals(Place.FIRST_SIDE, planner.next(s).go);
        s.time = 27;
        s.held = 0;
        assertEquals(Place.PARK, planner.next(s).go);
    }

    @Test
    public void aTipIsWorthMoreThanParking() {
        BiobuzzPlanner planner = new BiobuzzPlanner(new BiobuzzPlanner.Settings(), everywhere(2), null);
        BiobuzzPlanner.State s = new BiobuzzPlanner.State();
        s.time = 26;
        assertEquals("the last volley tips it for 20, parking is 5", Place.FIRST_SIDE, planner.next(s).go);
    }

    @Test
    public void goesElsewhereWhenAPlaceIsBlockedOrEmpty() {
        BiobuzzPlanner.State s = new BiobuzzPlanner.State();
        s.held = 0;
        s.left = new int[] {0, 4, 4};
        boolean[] closed = new boolean[Place.values().length];
        closed[Place.FIRST_FLOWER.ordinal()] = true;
        assertEquals(Place.SECOND_FLOWER, new BiobuzzPlanner(new BiobuzzPlanner.Settings(), everywhere(2), closed).next(s).go);
    }

    @Test
    public void believesTheCamera() {
        BiobuzzPlanner.State s = new BiobuzzPlanner.State();
        s.saw(false); // somebody tipped it
        assertEquals(0, s.firstSideUp(), 1e-9);
        assertEquals(1, s.tips(), 1e-9);
    }
}
