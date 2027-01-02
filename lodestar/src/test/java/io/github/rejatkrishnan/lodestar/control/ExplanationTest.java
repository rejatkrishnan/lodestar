package io.github.rejatkrishnan.lodestar.control;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.localization.PodCalibration;
import java.util.List;
import org.junit.Test;

/** What the robot has to do if one of the explanations is true, and how far it has come without noticing it. */
public class ExplanationTest {
    private static final double STEP = 0.01, VOLTS = 12.5;

    /** About what Auto Tune finds for the simulated robot. */
    private static final DriveModel MODEL =
            new DriveModel(1, 1.75, 1.35, 0.17, 0.19, 1.8, 0.034, 0.035, 0.2, 190, 165, 23, 260, 250, 0.015);

    private final List<Explanation> all = Explanations.of(new Explanation.Workshop(MODEL, false), new boolean[] {true, false, true, false}, 3,
            new PodCalibration(5, -5, -4, false, false, false), true);

    private Explanation find(String name) {
        for (Explanation one : all) if (one.toString().equals(name)) return one;
        throw new AssertionError(name);
    }

    /**
     * Somebody has put mixed-up cables back, and now a motor or an odometry wheel does nothing. The robot must not go on with the cables
     * of the last program then.
     */
    @Test
    public void callsForTheCablesThatItStandsFor() {
        Explanation usual = find("right"), mixedUp = find("fl>fr");
        for (String name : new String[] {"right", "0fl", "0br", "0left"}) {
            assertSame(name, usual, find(name).callsFor(mixedUp));
            assertSame(name, usual, find(name).callsFor(usual));
        }
        Explanations.addDead(all, mixedUp);
        assertSame(mixedUp, find("fl>fr 0bl").callsFor(mixedUp));
        assertSame(mixedUp, find("fl>fr 0bl").callsFor(usual));
        assertSame("something that holds the robot says nothing about its cables", mixedUp, find("held").callsFor(mixedUp));
    }

    /** The gyro makes up for the left wheel. Then the robot knows how far ahead it goes, and only the way to the side is missing. */
    @Test
    public void onlyCountsWhatNobodyElseMakesUpFor() {
        Explanation healthy = find("right"), stuck = find("0left+strafe"), blind = find("0all");
        double[] powers = {0.2, 0.9, 0.9, 0.2}; // ahead and to the left
        for (int i = 0; i < 60; i++) {
            for (Explanation one : new Explanation[] {healthy, stuck, blind}) one.drive(powers, VOLTS, 0, STEP);
            healthy.look(0, 1, STEP);
            stuck.misses(77, 0, 0, STEP);
            blind.misses(0, 0, 0, STEP);
        }
        healthy.follow(new double[4], 1); // now it stands
        healthy.look(0, 1, 0);
        double ahead = healthy.goes[0], left = healthy.goes[1];
        assertTrue(ahead + " ahead, " + left + " to the left", ahead > 5 && left > 5);
        assertEquals(0, stuck.missed[0], 0);
        assertEquals(left, stuck.missed[1], 1e-9);
        assertEquals(ahead, blind.missed[0], 1e-9);
        assertEquals(left, blind.missed[1], 1e-9);
    }

    /** What was to the left of the robot is ahead of it once it has turned to the left. */
    @Test
    public void turnsWithTheRobot() {
        Explanation stuck = find("0strafe");
        stuck.missed[1] = 10;
        for (int i = 0; i < 900; i++) stuck.misses(0, 0, Math.PI / 2 / 900, 0);
        assertEquals(10, stuck.missed[0], 0.05);
        assertEquals(0, stuck.missed[1], 0.05);
    }
}
