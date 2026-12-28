package io.github.rejatkrishnan.lodestar.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import org.junit.Test;

/** A camera sees the near side of another robot, and often not all of it. But this robot has to know where the middle of the other one is. */
public class NearSideTest {
    private static final CameraMount MOUNT = CameraMount.at(7, 0, 9).pitchUp(-15);
    private static final FloorScan VIEW = new FloorScan(160, 122, MOUNT, 160);

    private enum Seen { WHOLE, PARTLY, MOSTLY_BELOW, BELOW }

    /** Square robots of one size that are seen in one way: how many, how far off their middles are, and how far off that may be. */
    private static final class Robots {
        int n, farOff;
        double off, further, furtherAway, mayBeOff;

        Robots(double size, Seen how) {
            this(size, 0, how);
        }

        /** @param above inches between the floor and their frame. If that is more than 0, they stand on wheels */
        Robots(double size, double above, Seen how) {
            Random random = new Random(1);
            for (int i = 0; i < 6000; i++) {
                double away = 12 + 38 * random.nextDouble(), direction = Math.toRadians(-50 + 100 * random.nextDouble());
                double ahead = MOUNT.forward + away * Math.cos(direction), left = away * Math.sin(direction);
                RobotSighting s = look(ahead, left, size, above, 2 * Math.PI * random.nextDouble());
                if (s == null || how(s) != how) continue;
                double its = Math.hypot(s.side.middleAhead - ahead, s.side.middleLeft - left);
                n++;
                off += its;
                if (its > 4) farOff++;
                further += Math.hypot(s.side.middleAhead - MOUNT.forward, s.side.middleLeft) - away;
                furtherAway = Math.max(furtherAway, away - Math.hypot(s.side.middleAhead - MOUNT.forward, s.side.middleLeft));
                mayBeOff += Math.hypot(s.side.along, s.side.beside);
            }
            off /= n;
            further /= n;
            mayBeOff /= n;
        }

        private static Seen how(RobotSighting s) {
            return s.side.orNearer ? Seen.BELOW : s.orNearer ? Seen.MOSTLY_BELOW : s.onLeft || s.onRight ? Seen.PARTLY : Seen.WHOLE;
        }
    }

    /** What the camera sees of a robot, or null. If it looks like two, this is the larger part. */
    private static RobotSighting look(double ahead, double left, double size, double above, double turned) {
        List<RobotSighting> seen = new ArrayList<>();
        List<Solid> robot = new ArrayList<>();
        Pose at = new Pose(ahead, left, turned);
        robot.add(Solid.box("robot", at, size, size).between(above, 14));
        for (int i = 0; i < 4 && above > 0; i++) {
            Pose wheel = new Pose((i < 2 ? 1 : -1) * (size / 2 - 2.4), (i % 2 == 0 ? 1 : -1) * (size / 2 - 0.8), 0);
            robot.add(Solid.box("wheel", at.plusLocal(wheel), 2.4, 1.6).between(0, 4));
        }
        FloorScan.group(0, VIEW.scan(robot, Pose.ZERO, VIEW), (t, a, l) -> false, seen);
        assertTrue("one robot looks like " + seen.size(), seen.size() < (above > 0 ? 3 : 2));
        RobotSighting most = null;
        for (RobotSighting one : seen) if (most == null || one.width > most.width) most = one;
        return most;
    }

    @Test
    public void knowsTheMiddleWhicheverWayARobotIsTurned() {
        for (double size : new double[] {14, 16, 18}) {
            Robots all = new Robots(size, Seen.WHOLE);
            assertTrue(size + " in square, on average off by " + all.off + " in", all.n > 500 && all.off < 1.6);
            assertEquals("share of those that are over 4 in off", 0, (double) all.farOff / all.n, 0.02);
        }
    }

    /** One side of the robot, or an edge of it, is outside of the picture. The rest tells where its middle is. */
    @Test
    public void alsoWhenItOnlySeesAPart() {
        for (double size : new double[] {14, 16, 18}) {
            Robots all = new Robots(size, Seen.PARTLY);
            assertTrue(size + " in square, on average off by " + all.off + " in", all.n > 1000 && all.off < (size == 14 ? 2.8 : 1.4));
            assertEquals("share of those that are over 4 in off", 0, (double) all.farOff / all.n, 0.04);
        }
    }

    /** The camera sees some of the floor under a robot on wheels. That floor ends 12% further away than the frame above it begins, and more. */
    @Test
    public void goesByTheWheelsOfARobot() {
        for (double above : new double[] {0.5, 1, 1.5}) {
            for (Seen how : new Seen[] {Seen.WHOLE, Seen.PARTLY}) {
                Robots all = new Robots(16, above, how);
                String its = "frame " + above + " in above the floor, " + how + ": ";
                assertEquals(its + "inches too far away on average", 0, all.further, 1.7);
                assertTrue(its + "off by " + all.off + " in on average", all.off < 3);
                assertEquals(its + "share of those that are over 4 in off", 0, (double) all.farOff / all.n, 0.25);
            }
        }
    }

    /** Close to the camera, most of the robot's lower end is below the picture. But where that comes up at one side, it tells how far away it is. */
    @Test
    public void alsoWhenItsLowerEndIsMostlyBelowThePicture() {
        Robots all = new Robots(16, Seen.MOSTLY_BELOW), whole = new Robots(16, Seen.WHOLE);
        assertTrue("on average off by " + all.off + " in", all.n > 300 && all.off < 2.4);
        assertEquals("share of those that are over 4 in off", 0, (double) all.farOff / all.n, 0.15);
        assertTrue("it says that it is less sure: " + all.mayBeOff + " in, or " + whole.mayBeOff, all.mayBeOff > 2 * whole.mayBeOff);
    }

    /** When it sees no lower end at all, the robot may be anywhere between there and the camera, but not further away. */
    @Test
    public void saysWhenItMayAlsoBeNearer() {
        Robots all = new Robots(16, Seen.BELOW);
        assertTrue("robots like that: " + all.n, all.n > 300);
        assertTrue("one was " + all.furtherAway + " in further away", all.furtherAway < 2);
    }

    /** Its near corner points at the camera. It is further from there to its middle than from the middle of a side. */
    @Test
    public void aCornerInFrontIsFurtherFromTheMiddle() {
        RobotSighting flat = look(47, 0, 16, 0, 0), corner = look(47, 0, 16, 0, Math.PI / 4);
        assertEquals("inches ahead of the near side to the middle", 8, flat.side.middleAhead - flat.ahead, 1);
        assertEquals(47, flat.side.middleAhead, 1);
        assertEquals(47, corner.side.middleAhead, 1.5);
        assertEquals("inches to the left", 0, corner.side.middleLeft, 0.5);
        assertTrue("the outline of a corner is wider: " + corner.width, corner.width > flat.width + 4);
    }

    /** Somebody else's watcher only says where the near side is and how wide it is. That counts as a flat one. */
    @Test
    public void aSightingWithoutAPictureIsAFlatSide() {
        RobotSighting ahead = new RobotSighting(0, 40, 0, 16), aside = new RobotSighting(0, 30, 30, 16);
        assertEquals(48.5, ahead.side.middleAhead, 1.5);
        assertEquals(0, ahead.side.middleLeft, 0.1);
        assertEquals(30 + 8.5 * Math.sqrt(0.5), aside.side.middleAhead, 1.5);
        assertEquals(aside.side.middleAhead, aside.side.middleLeft, 0.1);
        RobotSighting part = new RobotSighting(0, 40, 0, 6, false, true, false);
        assertTrue("it goes on to the left, so its middle is there: " + part.side.middleLeft, part.side.middleLeft > 3 && part.side.middleLeft < 8);
    }
}
