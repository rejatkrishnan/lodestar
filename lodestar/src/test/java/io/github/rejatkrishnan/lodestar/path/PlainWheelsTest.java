package io.github.rejatkrishnan.lodestar.path;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import java.util.List;
import java.util.Random;
import org.junit.Test;

/** Plain wheels only roll ahead and back. So whatever path a team writes, the robot needs a way that such wheels can really drive. */
public class PlainWheelsTest {
    /** Where the axle may be: in front of the middle or behind it. */
    private static final double[] PIVOTS = {-5.5, 5.5, -2, 0};

    private static double between(Random r, double a, double b) {
        return a + (b - a) * r.nextDouble();
    }

    /** One of the paths that somebody might write, with stops, bends and turns. */
    private static Path any(int seed) {
        Random r = new Random(seed * 7919L + 12345);
        double x = between(r, -50, 50), y = between(r, -50, 50);
        PathBuilder path = Path.from(x, y, 45 * r.nextInt(8)).cornerRadius(4 * r.nextInt(3));
        for (int k = 1 + r.nextInt(5); k > 0; k--) {
            Vec2 to = Vec2.of(between(r, -55, 55), between(r, -55, 55)), bend = Vec2.of(between(r, -55, 55), between(r, -55, 55));
            if (r.nextInt(6) == 0) to = Vec2.of(x + between(r, -6, 6), y + between(r, -6, 6)); // only a few inches
            int shape = r.nextInt(3);
            if (shape == 0) path.curveTo(bend.x, bend.y, to.x, to.y);
            else if (shape == 1) path.through(bend, to);
            else path.lineTo(to.x, to.y);
            x = to.x;
            y = to.y;
            int looks = r.nextInt(6);
            if (looks < 2) path.turnTo(45 * r.nextInt(8));
            else if (looks == 2) path.faceBackward();
            else if (looks == 3) path.facePoint(0, 0);
        }
        return path.build();
    }

    private static Vec2 axle(Pose p, double pivot) {
        return new Vec2(p.x + pivot * Math.cos(p.heading), p.y + pivot * Math.sin(p.heading));
    }

    private static Vec2 axle(Path leg, int i, double pivot) {
        return new Vec2(leg.x[i] + pivot * Math.cos(leg.heading[i]), leg.y[i] + pivot * Math.sin(leg.heading[i]));
    }

    private static double apart(Vec2 a, Vec2 b) {
        return Math.hypot(a.x - b.x, a.y - b.y);
    }

    /** Where one part ends, the robot can only turn around its axle before the next one begins. */
    @Test
    public void eachPartBeginsWhereTheLastOneEnds() {
        for (int seed = 0; seed < 300; seed++) {
            Path path = any(seed);
            for (double pivot : PIVOTS) {
                List<Path> legs = PlainWheels.legs(path, pivot);
                assertEquals(path.legs().size(), legs.size());
                Pose stands = path.start();
                for (int k = 0; k < legs.size(); k++) {
                    double gap = apart(axle(stands, pivot), axle(legs.get(k).start(), pivot));
                    // Where less than an inch is left to drive, it is a little beside that at both ends.
                    assertTrue("path " + seed + ", axle " + pivot + ", part " + k + ": " + gap + " in", gap < 1.01);
                    stands = legs.get(k).end();
                }
                double off = apart(axle(stands, pivot), axle(path.end(), pivot));
                assertTrue("path " + seed + ", axle " + pivot + " ends " + off + " in off", off < 1.01);
            }
        }
    }

    /** The axle goes where the wheels point, ahead or back. Only in the sharpest hooks that takes a few inches. */
    @Test
    public void theWheelsOnlyRoll() {
        double sum = 0;
        int all = 0, steep = 0;
        for (int seed = 0; seed < 300; seed++) {
            Path path = any(seed);
            for (double pivot : PIVOTS) {
                for (Path leg : PlainWheels.legs(path, pivot)) {
                    for (int i = 1; i < leg.size(); i++) {
                        Vec2 a = axle(leg, i - 1, pivot), b = axle(leg, i, pivot);
                        double h = (leg.heading[i - 1] + leg.heading[i]) / 2, aside = (b.y - a.y) * Math.cos(h) - (b.x - a.x) * Math.sin(h);
                        sum += Math.abs(aside) / leg.step();
                        all++;
                        if (Math.abs(aside) / leg.step() > 0.2) steep++;
                    }
                }
            }
        }
        assertEquals("inches to the side on each inch", 0, sum / all, 0.01);
        assertTrue(steep + " of " + all, steep < 0.006 * all);
    }

    @Test
    public void looksAheadOrBackWhicheverIsCloser() {
        for (double pivot : PIVOTS) {
            Path ahead = Path.from(0, 0, 0).lineTo(40, 0).build(), turned = Path.from(0, 0, 80).lineTo(40, 0).turnTo(80).build();
            Path back = Path.from(0, 0, 180).lineTo(40, 0).build(), half = Path.from(0, 0, 90).lineTo(40, 0).turnTo(90).build();
            for (Path path : new Path[] {ahead, turned, back, half}) {
                Path leg = PlainWheels.legs(path, pivot).get(0);
                double looks = Math.cos(leg.poseAt(0.5).heading);
                assertEquals(path + ", axle " + pivot, path == back ? -1 : 1, looks, 1e-3);
            }
        }
    }

    /** The middle of the robot stays on the path, although that isn't the point that it turns around. */
    @Test
    public void itsMiddleStaysOnThePath() {
        Path path = Path.from(-50, -20, 0).curveTo(0, -20, 0, 0).curveTo(0, 20, 50, 20).build();
        Path back = Path.from(50, 20, 0).curveTo(0, 20, 0, 0).curveTo(0, -20, -50, -20).build();
        for (double pivot : PIVOTS) {
            for (Path p : new Path[] {path, back}) {
                for (Path leg : PlainWheels.legs(p, pivot)) {
                    for (double share = 0.1; share < 0.9; share += 0.01) {
                        Pose at = leg.poseAt(share);
                        double off = 99;
                        for (double near = share - 0.05; near <= share + 0.05; near += 0.0005) off = Math.min(off, at.distanceTo(p.poseAt(near)));
                        assertTrue("axle " + pivot + ", at " + share + " " + off + " in off", off < 0.3);
                    }
                }
            }
        }
    }

    /** In a hook that is tighter than the robot is long, its wheels would fall far behind. So there it goes a little inside. */
    @Test
    public void cutsHooksThatAreTooTight() {
        for (double pivot : new double[] {-5.5, 5.5}) {
            Path hook = Path.from(0, 0, 0).lineTo(40, 0).curveTo(43, 0, 43, 1.5).curveTo(43, 3, 40, 3).lineTo(0, 3).build();
            List<Path> legs = PlainWheels.legs(hook, pivot);
            assertEquals(1, legs.size());
            Path leg = legs.get(0);
            double furthest = 0, rolls = 1;
            for (double share = 0.05; share < 0.95; share += 0.002) {
                Pose at = leg.poseAt(share);
                double off = 99;
                for (double near = 0; near <= 1; near += 0.002) off = Math.min(off, at.distanceTo(hook.poseAt(near)));
                furthest = Math.max(furthest, off);
            }
            PathSample at = new PathSample();
            for (double s = 1; s < leg.length() - 1; s += 0.5) {
                leg.sample(s, at);
                rolls = Math.min(rolls, at.tx * Math.cos(at.heading) + at.ty * Math.sin(at.heading));
            }
            assertTrue("axle " + pivot + ": " + furthest + " in off", furthest < 6.2);
            assertTrue("axle " + pivot + ": it has to get on by rolling, but that is only " + rolls, rolls > 0.1);
        }
    }

    /** What the way finder makes says exactly how the robot goes: how it turns first, where it drives, and how it turns at last. */
    @Test
    public void waysOfItsOwnStayAsTheyAre() {
        double[][] x = {line(0, 30), line(30, 30)}, y = {line(0, 0), line(0, 20)};
        Pose start = Pose.of(-5, 0, 0), end = Pose.of(30, 15, 90); // the axle is 5 inches in front of its middle
        Path way = PlainWheels.way(x, y, new boolean[] {false, false}, 5, start, end);
        assertTrue(way.rolls());
        assertFalse(Path.from(0, 0, 0).lineTo(30, 0).build().rolls());
        assertEquals(2, PlainWheels.legs(way, 5).size());
        assertEquals(way.legs(), PlainWheels.legs(way, 5));
        assertEquals(50, way.length(), 0.1);
        assertEquals(0, way.start().distanceTo(start), 1e-9);
        assertEquals(0, way.end().distanceTo(end), 1e-9);
        assertEquals(25, way.legs().get(0).end().x, 0.05);
        assertEquals(-5, way.legs().get(1).start().y, 0.05);

        // Nobody remembers a way in every loop, so a new one that is the same has to count as the same.
        assertEquals(way, PlainWheels.way(x, y, new boolean[] {false, false}, 5, start, end));
        assertEquals(way.hashCode(), PlainWheels.way(x, y, new boolean[] {false, false}, 5, start, end).hashCode());
        assertNotEquals(way, PlainWheels.way(x, y, new boolean[] {false, false}, 5, start, Pose.of(30, 15, 0)));
        assertNotEquals(way, PlainWheels.way(x, y, new boolean[] {false, true}, 5, start, end));

        for (Path other : new Path[] {way.mirrored(), way.rotated()}) {
            assertTrue(other.rolls());
            assertEquals(2, other.legs().size());
            assertEquals(way.length(), other.length(), 1e-6);
        }
        assertEquals(0, way.mirrored().end().distanceTo(end.mirrored()), 1e-9);
        assertEquals(0, Angles.wrap(way.rotated().end().heading - end.rotated().heading), 1e-9);

        Path first = way.legs().get(0), second = way.legs().get(1);
        assertEquals(1, PlainWheels.only(first).legs().size());
        assertEquals(0, PlainWheels.only(first, start, end).end().distanceTo(end), 1e-9);
        assertEquals(way, PlainWheels.before(first, PlainWheels.only(second, second.start(), end)));
        Path longer = PlainWheels.only(PlainWheels.way(new double[][] {line(-10, 30)}, new double[][] {line(0, 0)}, new boolean[1], 5,
                Pose.of(-15, 0, 0), Pose.of(25, 0, 0)).legs().get(0));
        assertEquals(60, PlainWheels.behind(longer.legs().get(0), way).length(), 0.1);
    }

    private static double[] line(double from, double to) {
        double[] all = new double[41];
        for (int i = 0; i <= 40; i++) all[i] = from + (to - from) * i / 40;
        return all;
    }

    /** In a hook, the robot gets on by turning while its wheels nearly stand. So where it is on its path also depends on how it faces. */
    @Test
    public void knowsHowFarItIs() {
        PathSample at = new PathSample(), found = new PathSample();
        for (int seed = 0; seed < 100; seed++) {
            for (double pivot : PIVOTS) {
                for (Path leg : PlainWheels.legs(any(seed), pivot)) {
                    for (double s = 0; s < leg.length(); s += 3.3) {
                        leg.sample(s, at);
                        double c = Math.cos(at.heading), sn = Math.sin(at.heading);
                        double is = PlainWheels.closest(leg, at.x + pivot * c, at.y + pivot * sn, c, sn, pivot, Math.max(0, s - 1), found);
                        String what = "path " + seed + ", axle " + pivot + ", " + s + " of " + leg.length() + " in";
                        assertEquals(what, s, is, 0.3);
                    }
                }
            }
        }
    }
}
