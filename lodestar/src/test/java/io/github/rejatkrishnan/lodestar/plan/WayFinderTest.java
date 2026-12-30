package io.github.rejatkrishnan.lodestar.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.control.DriveModel;
import io.github.rejatkrishnan.lodestar.control.Tuning;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.season.Game;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Random;
import org.junit.Test;

/** The robot finds a way from wherever it is to wherever it should go, and nothing that stands on the field is on it. */
public class WayFinderTest {
    private static final double WALL = Game.FIELD_WALL;
    private static final List<Obstacle> FIELD = new Biobuzz().obstacles(), NOTHING = Collections.emptyList();

    /** For a robot that is too tall to drive through under the HIVEs. */
    private static final List<Obstacle> CLOSED = new Biobuzz().obstacles(30);

    private static final DriveModel MODEL = RobotCalibration.usual().model;

    private double length = 17, width = 15;
    private List<Obstacle> things = FIELD, offLimits = NOTHING;

    private Path find(WayFinder finder, Pose from, Twist velocity, Pose to) {
        return finder.find(from, velocity, to, MODEL, new Tuning(), 12);
    }

    private Path find(Pose from, Pose to) {
        return find(new WayFinder(length, width, WALL, things, offLimits), from, Twist.ZERO, to);
    }

    private double room(Pose at) {
        return new Outline(length, width, things).room(at);
    }

    private double room(Path way) {
        return new Outline(length, width, things).room(way);
    }

    private Pose anywhere(Random random) {
        return new Outline(length, width, things).anywhere(random);
    }

    private static void leads(Path way, Pose from, Pose to) {
        assertEquals(0, way.start().distanceTo(from), 1e-6);
        assertEquals(0, way.end().distanceTo(to), 1e-6);
        assertEquals("it would have to turn at the start", 0, Angles.wrap(way.start().heading - from.heading), 1e-6);
        assertEquals("it would have to turn at the end", 0, Angles.wrap(way.end().heading - to.heading), 1e-6);
    }

    @Test
    public void leadsFromAnywhereToAnywhere() {
        Random random = new Random(28);
        int stops = 0, close = 0, count = 1200;
        for (int i = 0; i < count; i++) {
            length = 12 + 6 * random.nextDouble();
            width = 12 + 6 * random.nextDouble();
            Pose from = anywhere(random), to = anywhere(random);
            String what = i + ": " + from + " to " + to;
            Path way = find(from, to);
            assertNotNull(what, way);
            leads(way, from, to);
            double room = room(way);
            assertTrue(what + ": " + room + " in of room", room > -0.2);
            if (way.legs().size() > 1) stops++;
            if (Math.min(room(from), room(to)) > 2 && room < 1.5) close++;
        }
        assertTrue(stops + " of them have a stop", stops < 0.04 * count);
        assertTrue(close + " of them come close to something", close < 0.03 * count);
    }

    /** It is a rope pulled tight, and the robot passes the corners of the HIVE with one of its flat sides. */
    @Test
    public void passesCloseToTheHive() {
        length = width = 18;
        things = CLOSED;
        Path way = find(Pose.of(44, -12.75, 180), Pose.of(-44, -12.75, 0));
        assertEquals(1, way.legs().size());
        assertEquals(3, room(way), 0.5);
        assertTrue(way.length() + " in", way.length() < 112);
    }

    /** No robot may be so tall that it doesn't fit there. The lower it is, the closer it can pass the legs, because they lean inward. */
    @Test
    public void drivesThroughUnderTheHive() {
        length = width = 18;
        Pose from = Pose.of(44, -12.75, 180), to = Pose.of(-44, -12.75, 0);
        Path tall = find(from, to);
        assertEquals(1, tall.legs().size());
        assertTrue("with " + room(tall) + " in of room", room(tall) > 1.5);
        assertTrue(tall.length() + " in", tall.length() < 94);
        things = new Biobuzz().obstacles(14);
        Path low = find(from, to);
        assertTrue("with " + room(low) + " in of room", room(low) > 1.5);
        assertTrue(low.length() + " in instead of " + tall.length(), low.length() < tall.length() - 1);
        // The largest robot that the rules allow after the start.
        length = 24;
        things = FIELD;
        Path large = find(from, to);
        assertTrue("with " + room(large) + " in of room", room(large) > 0.6);
        assertTrue(large.length() + " in", large.length() < 100);
    }

    /**
     * Another robot stands against this one. Cameras are off by an inch or two, so on the map the two overlap. It can't stay away from that one at
     * first, but that is no reason to drive into the HIVE.
     */
    @Test
    public void staysAwayFromTheHiveNextToAnotherRobot() {
        Random random = new Random(33);
        int ways = 0, none = 0, close = 0;
        while (ways < 200) {
            Pose from = new Pose(-35 + 70 * random.nextDouble(), -40 + 80 * random.nextDouble(), 2 * Math.PI * random.nextDouble()), to = anywhere(random);
            double has = room(from), way = 2 * Math.PI * random.nextDouble(), away = 25;
            if (has < 1.2 || has > 4 || room(to) < 1.2) continue;
            Obstacle other;
            do {
                away -= 0.05;
                other = Obstacle.circle("robot", from.x + away * Math.cos(way), from.y + away * Math.sin(way), 9.5);
            } while (other.clearance(from, length, width) > -2.5);
            boolean free = Math.max(Math.abs(other.x), Math.abs(other.y)) < WALL - 9.5 && other.clearance(to, length, width) > 1;
            for (Obstacle o : FIELD) free &= o.distanceTo(other.x, other.y) > 9.5;
            if (!free) continue;
            ways++;
            Path found = find(new WayFinder(length, width, WALL, FIELD, NOTHING).besides(Collections.singletonList(other)), from, Twist.ZERO, to);
            if (found == null) none++;
            else if (room(found) < 0.4) close++;
        }
        assertTrue("no way in " + none, none < 0.15 * ways);
        assertTrue("too close to the HIVE or a wall in " + close, close < 0.03 * ways);
    }

    /** Exactly ahead, back or to a side it is the quickest. */
    @Test
    public void facesAlongItsWheelsOnTheWay() {
        for (double heading : new double[] {30, 75, 130, 200, 290}) {
            Path way = find(Pose.of(-52, -45, heading), Pose.of(52, -45, heading + 40));
            double along = Math.toDegrees(Math.atan2(way.poseAt(0.6).y - way.poseAt(0.4).y, way.poseAt(0.6).x - way.poseAt(0.4).x));
            double beside = Math.IEEEremainder(way.poseAt(0.5).headingDegrees() - along, 90);
            assertEquals(0, beside, 2);
        }
    }

    @Test
    public void isTheSameForBlue() {
        Random random = new Random(3);
        for (int i = 0; i < 50; i++) {
            Pose from = anywhere(random), to = anywhere(random);
            Path red = find(from, to), blue = find(from.rotated(), to.rotated());
            assertEquals(red.length(), blue.length(), 0.01);
            for (int k = 0; k <= 20; k++) {
                Pose should = red.poseAt(k / 20.0).rotated(), is = blue.poseAt(k / 20.0);
                assertEquals(0, should.distanceTo(is), 0.01);
                assertEquals(0, Angles.wrap(should.heading - is.heading), 0.001);
            }
        }
    }

    /** At 60 in/s it needs more than half a foot to stop, whatever it wants. */
    @Test
    public void aRobotThatDrivesCanNotTurnOffAtOnce() {
        WayFinder finder = new WayFinder(length, width, WALL, FIELD, NOTHING);
        Pose here = Pose.of(-20, -47, 0);
        Twist ahead = new Twist(60, 0, 0);
        Path on = find(finder, here, ahead, Pose.of(50, -10, 90));
        leads(on, here, Pose.of(50, -10, 90));
        Pose soon = on.poseAt(3 / on.length());
        assertEquals("it goes on ahead first", 0, Math.toDegrees(Math.atan2(soon.y - here.y, soon.x - here.x)), 3);

        // When it has to turn back, its way only begins where it stops.
        Path back = find(finder, here, ahead, Pose.of(-60, -47, 0));
        assertTrue("it begins at " + back.start(), back.start().x > here.x + 5 && back.start().x < here.x + 20);
        assertEquals(here.y, back.start().y, 0.1);

        // It also turns on for a moment.
        Path turning = find(finder, here, new Twist(0, 0, 6), Pose.of(50, -45, 0));
        assertEquals(35, turning.start().headingDegrees(), 25);

        // With a wall right in front of it, it only goes on as far as there is room.
        Pose atWall = Pose.of(55, -47, 0);
        Path away = find(finder, atWall, ahead, Pose.of(20, -45, 0));
        assertTrue(away.start().x + length / 2 < WALL - 1.5);
    }

    @Test
    public void goesAroundMoreThings() {
        things = new ArrayList<>(CLOSED);
        things.add(Obstacle.box("partner", -10, -70, 10, -52));
        things.add(Obstacle.circle("balls", 44, -36, 6));
        Pose from = Pose.of(58, -55, 90), to = Pose.of(-50, -50, 0);
        assertEquals(3, room(find(from, to)), 0.5);
        // The same if somebody only finds out about them later.
        List<Obstacle> all = things, more = things.subList(CLOSED.size(), all.size());
        Path later = find(new WayFinder(length, width, WALL, CLOSED, NOTHING).besides(more), from, Twist.ZERO, to);
        assertEquals(3, room(later), 0.5);
        things = CLOSED;
        assertTrue("without them, there is a shorter one", find(from, to).length() < later.length() - 3);
    }

    /** Between two things there may be room for the robot, but not for turning. */
    @Test
    public void passesThroughAGapWhereItCanNotTurn() {
        length = 14;
        width = 18;
        List<Obstacle> gap = Collections.singletonList(Obstacle.box("something", -24, -51.6, -12, -25)); // 19 in away from the wall
        things = new ArrayList<>(CLOSED);
        things.addAll(gap);
        Pose from = Pose.of(-55, -45, 45), to = Pose.of(45, -45, 0);
        Path through = find(from, to);
        assertTrue(through.length() + " in", through.length() < 110);
        assertTrue(room(through) > 0.6);
        assertEquals("with its short side", 90, Math.abs(Math.IEEEremainder(through.poseAt(0.35).headingDegrees(), 180)), 10);

        // It also does that if nobody knows exactly where these things are, and there is no other way.
        List<Obstacle> closed = new ArrayList<>(gap);
        closed.add(Obstacle.box("fence", -24, 25, -12, 71));
        Path only = find(new WayFinder(length, width, WALL, CLOSED, NOTHING).besides(closed), from, Twist.ZERO, to);
        assertTrue(only.length() + " in", only.length() < 110);
        assertTrue(room(only) > 0);
    }

    /** Nobody knows exactly where the other robots are. So it rather goes around them than through between them, unless that is much longer. */
    @Test
    public void passesBetweenTwoRobotsIfThatIsMuchShorter() {
        length = 14;
        width = 18;
        Pose from = Pose.of(-45, 0, 90), to = Pose.of(45, 0, 90);
        for (double end : new double[] {24, 40}) {
            things = Arrays.asList(Obstacle.box("one", -6, -71, 6, -9.5), Obstacle.box("another", -6, 9.5, 6, end)); // 19 in apart
            assertEquals("inches", 90, find(from, to).length(), 1);
            Path way = find(new WayFinder(length, width, WALL, NOTHING, NOTHING).besides(things), from, Twist.ZERO, to);
            assertEquals("inches", end == 24 ? 118 : 90, way.length(), 3);
            assertTrue(room(way) > (end == 24 ? 2 : 0.6));
        }
    }

    /** The red robot that this is about stands in the way to the other side of its half. Blue's half would be free. */
    @Test
    public void staysOffTheOtherAlliancesSide() {
        Obstacle partner = Obstacle.box("partner", -9, -57, 9, -39);
        for (boolean blue : new boolean[] {false, true}) {
            Pose from = Pose.of(44, -12.75, 180), to = Pose.of(-44, -12.75, 0), there = Pose.of(44, 12.75, 180);
            things = new ArrayList<>(FIELD);
            things.add(blue ? partner.rotated() : partner);
            offLimits = NOTHING;
            Path anywhere = blue ? find(from.rotated(), to.rotated()).rotated() : find(from, to);
            assertEquals("through under the HIVE", 0, anywhere.poseAt(0.5).y, 5);
            offLimits = new Biobuzz().offLimits(blue ? from.rotated() : from);
            assertNull(blue ? find(from.rotated(), to.rotated()) : find(from, to));
            // Its program may send it there, and back again.
            assertNotNull(blue ? find(from.rotated(), there.rotated()) : find(from, there));
            assertNotNull(blue ? find(there.rotated(), to.rotated()) : find(there, to));
        }
        assertTrue("nobody knows whose side it is", new Biobuzz().offLimits(Pose.ZERO).isEmpty());
    }

    /** It costs nothing as long as nobody is in the way. */
    @Test
    public void hasRoomEnoughOnItsOwnSide() {
        Random random = new Random(4);
        for (int i = 0; i < 300; i++) {
            things = CLOSED;
            Pose from = anywhere(random), to = anywhere(random);
            from = from.y > 0 ? from.rotated() : from;
            to = to.y > 0 ? to.rotated() : to;
            if (Math.max(from.y, to.y) > -8) continue;
            offLimits = NOTHING;
            double shortest = find(from, to).length();
            offLimits = new Biobuzz().offLimits(from);
            things = FIELD; // but it doesn't drive through under the HIVE, where it couldn't stay on its own side
            Path way = find(from, to);
            assertEquals(shortest, way.length(), 0.05 * shortest + 2);
            for (int k = 0; k <= 100; k++) {
                Pose p = way.poseAt(k / 100.0);
                double reaches = p.y + (length * Math.abs(Math.sin(p.heading)) + width * Math.abs(Math.cos(p.heading))) / 2;
                assertTrue(from + " to " + to + " reaches " + reaches, reaches < 5);
            }
        }
    }

    @Test
    public void saysWhatIsAlreadyThere() {
        WayFinder finder = new WayFinder(length, width, WALL, FIELD, NOTHING);
        assertNull(finder.whatIsAt(Pose.of(44, -12.75, 180)));
        assertNull("there is room under the HIVE", finder.whatIsAt(Pose.of(0, 0, 180)));
        assertEquals("the HIVE frame", finder.whatIsAt(Pose.of(0, -20, 180)));
        assertEquals("the HIVE frame", new WayFinder(length, width, WALL, CLOSED, NOTHING).whatIsAt(Pose.of(20, -12.75, 180)));
        assertEquals("the FLOWER", finder.whatIsAt(Pose.of(-62, -23, 0)));
        assertEquals("the wall", finder.whatIsAt(Pose.of(68, 0, 0)));
        assertNull(find(Pose.of(50, 0, 0), Pose.of(0, 25, 0)));
        // A place that is only a little too close is no mistake. Fields and measuring tapes differ by an inch.
        Pose atWall = Pose.of(WALL - length / 2 + 1, -45, 0);
        assertNull(finder.whatIsAt(atWall));
        leads(find(Pose.of(0, -45, 0), atWall), Pose.of(0, -45, 0), atWall);
    }

    @Test
    public void saysThatThereIsNoWay() {
        things = new ArrayList<>(FIELD);
        things.add(Obstacle.box("fence", 30, -71, 34, -30));
        things.add(Obstacle.box("fence", 34, -34, 71, -30));
        assertNull(find(Pose.of(0, -45, 0), Pose.of(52, -52, 0)));
        assertNotNull("inside of it, there is one", find(Pose.of(52, -52, 0), Pose.of(50, -50, 90)));
    }

    @Test
    public void goesStraightToWhatIsNextToIt() {
        WayFinder finder = new WayFinder(length, width, WALL, FIELD, NOTHING);
        Pose here = Pose.of(45, -45, 20);
        assertTrue(finder.isNextTo(here, here));
        assertTrue(finder.isNextTo(here, Pose.of(50, -42, 150)));
        assertFalse("too far", finder.isNextTo(here, Pose.of(45, -30, 20)));
        Pose atWall = Pose.of(WALL - length / 2, -45, 0);
        assertTrue(finder.isNextTo(atWall, atWall));
        assertTrue(finder.isNextTo(atWall, Pose.of(WALL - length / 2, -40, 0)));
        assertFalse("its corners would hit the wall", finder.isNextTo(atWall, Pose.of(WALL - length / 2, -40, 180)));
        leads(find(atWall, atWall.rotated()), atWall, atWall.rotated());
        // It drives away from the wall for that, and comes back.
        Pose turned = Pose.of(WALL - length / 2, -45, 180);
        Path around = find(atWall, turned);
        leads(around, atWall, turned);
        assertTrue(room(around) > -0.01);
        List<Obstacle> partner = Collections.singletonList(Obstacle.circle("partner", 52, -35, 9));
        assertFalse("its partner is there", new WayFinder(length, width, WALL, partner, NOTHING).isNextTo(here, Pose.of(50, -42, 150)));
    }

    /** Nobody needs one, but it must not end the program. */
    @Test
    public void hasNoWayToWhereItIs() {
        assertNull(find(Pose.of(45, -45, 20), Pose.of(45, -45, 20)));
    }
}
