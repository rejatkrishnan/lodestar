package io.github.rejatkrishnan.lodestar.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import java.util.Random;
import org.junit.Test;

/** What stands on the field as it really is: what cameras see, and what the simulated robot runs into. */
public class SolidTest {
    private static boolean isIn(Obstacle outline, double x, double y) {
        return outline.distanceTo(x, y) < 1e-9;
    }

    @Test
    public void onlyWhatIsLowerThanTheRobotIsInItsWay() {
        Solid bar = Solid.box("bar", 10, 20, 30, 2).between(12, 14);
        assertFalse(bar.leans());
        assertNull("a robot that is 11 inches tall fits underneath", bar.below(11));
        Obstacle its = bar.below(13);
        assertEquals("bar", its.name);
        assertTrue(isIn(its, 24.9, 20.9) && isIn(its, -4.9, 19.1));
        assertFalse(isIn(its, 25.1, 20) || isIn(its, 10, 21.1));
    }

    /** It is in the way from where it stands on the floor to where it is as high up as the robot. */
    @Test
    public void whatLeansIsInTheWayAllAlong() {
        Solid leg = Solid.box("leg", 0, 0, 2, 2).between(0, 40).leaning(0.5, -0.25);
        assertTrue(leg.leans());
        Obstacle low = leg.below(8), tall = leg.below(20);
        for (double up = 0; up <= 20; up += 4) {
            Vec2 there = new Vec2(0.5 * up, -0.25 * up);
            assertTrue(up + " in up", isIn(tall, there.x, there.y));
            assertEquals(up + " in up", up <= 8, isIn(low, there.x, there.y));
        }
        assertFalse(isIn(tall, 0, 3) || isIn(tall, 12, -5) || isIn(tall, -1.5, 0));
    }

    /** How far a line of sight passes from a leg, compared with the slow way: trying many places on both. */
    @Test
    public void howFarALineOfSightPasses() {
        Random random = new Random(1);
        int close = 0;
        for (int i = 0; i < 300; i++) {
            Solid leg = Solid.box("leg", 10 * random.nextGaussian(), 10 * random.nextGaussian(), 1, 1).between(0, 41)
                    .leaning(random.nextDouble() - 0.5, random.nextDouble() - 0.5);
            double x = -40 + 20 * random.nextDouble(), y = 30 * random.nextGaussian(), up = 6 + 14 * random.nextDouble();
            double toX = 30 + 30 * random.nextDouble(), toY = 30 * random.nextGaussian(), least = 1e9;
            for (int k = 0; k <= 500; k++) {
                double t = k / 500.0, px = x + t * (toX - x), py = y + t * (toY - y), pz = up * (1 - t);
                // The closest place on the leg's middle line, which goes from the floor up to 41 inches
                double lx = leg.leansX, ly = leg.leansY, dx = px - leg.x, dy = py - leg.y;
                double high = Math.max(0, Math.min(41, (dx * lx + dy * ly + pz) / (lx * lx + ly * ly + 1)));
                least = Math.min(least, Math.sqrt(sq(dx - lx * high) + sq(dy - ly * high) + sq(pz - high)));
            }
            double says = leg.from(x, y, up, toX, toY, 5);
            if (least < 5) {
                close++;
                assertEquals("line " + i, least, says, 0.05);
            } else {
                assertTrue("line " + i + " passes at " + least + ", not at " + says, says > 4.95);
            }
        }
        assertTrue("lines that pass close by: " + close, close > 30);
    }

    private static double sq(double x) {
        return x * x;
    }

    /** What the robot goes around when it finds its own way has to cover everything that it could run into. */
    @Test
    public void theMapOfTheFieldKnowsAboutEverything() {
        Biobuzz game = new Biobuzz();
        assertEquals("2 bars, 4 legs and 4 FLOWERs", 10, game.solids().size());
        for (double height : new double[] {6, 10, 14, 18, 24, 29}) {
            for (Solid each : game.solids()) {
                for (Vec2 corner : each.below(height).corners()) {
                    double away = 99;
                    for (Obstacle o : game.obstacles(height)) away = Math.min(away, o.distanceTo(corner.x, corner.y));
                    // The map has round FLOWERs. The corners here are only those of a box around them.
                    double most = each.name.equals("FLOWER") ? 1 : 0.1;
                    assertTrue(each + " sticks out by " + away + " for a robot " + height + " in tall", away < most);
                }
            }
        }
        assertEquals("a robot whose height nobody has said is taken to be as tall as the rules allow", 29, game.tallest(), 0);
    }

    /** Red and blue have the same field, turned around. */
    @Test
    public void theFieldIsTheSameForBothAlliances() {
        Biobuzz game = new Biobuzz();
        for (Solid each : game.solids()) {
            boolean found = false;
            for (Solid other : game.solids()) {
                found |= Math.hypot(each.x + other.x, each.y + other.y) < 0.01 && Math.abs(each.leansX + other.leansX) < 1e-6
                        && Math.abs(each.leansY + other.leansY) < 1e-6 && each.halfLength == other.halfLength;
            }
            assertTrue(each + " is only on one side", found);
        }
        Obstacle leg = Solid.box("leg", new Pose(3, 4, Math.PI / 2), 6, 2).below(10);
        assertTrue("a box may be turned", isIn(leg, 3, 6.9) && !isIn(leg, 4.5, 4));
    }
}
