package io.github.rejatkrishnan.lodestar.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.control.DriveModel;
import io.github.rejatkrishnan.lodestar.control.Tuning;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.path.PathSample;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.season.Game;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Random;
import org.junit.Test;

/** The robot drives over balls so that they get into its intake. */
public class WayToBallsTest {
    private static final double LENGTH = 17, WIDTH = 15, INTAKE = 11, WORTH = 3;
    private static final List<Obstacle> FIELD = new Biobuzz().obstacles(14);

    /** A ball in the intake is no further than so many inches in front of it, and no further inside than the second number. */
    private static final double BEFORE = 0.3, INSIDE = 1.6;

    private double length = LENGTH, width = WIDTH, intake = INTAKE, faces, reaches;
    private final List<SeenBall> wanted = new ArrayList<>(), unwanted = new ArrayList<>();
    private final List<Obstacle> things = new ArrayList<>(FIELD);

    private static SeenBall ball(BallKind kind, double x, double y) {
        SeenBall b = new SeenBall(kind, 0, 70.67);
        b.starts(x, y, 0.3);
        return b;
    }

    private SeenBall pollen(double x, double y) {
        SeenBall b = ball(Biobuzz.POLLEN, x, y);
        wanted.add(b);
        return b;
    }

    private SeenBall nectar(double x, double y) {
        SeenBall b = ball(Biobuzz.BLUE_NECTAR, x, y);
        unwanted.add(b);
        return b;
    }

    private WayToBalls ways() {
        WayFinder finder = new WayFinder(length, width, Game.FIELD_WALL, things, Collections.emptyList());
        Intake its = new Intake(length, width, intake, faces, reaches);
        return new WayToBalls(its, Game.FIELD_WALL, things, finder, way -> 200, DriveModel.untuned(), new Tuning(), 12.5);
    }

    private WayToBalls.Found over(Pose from, Twist moves, int most, List<Pose> then) {
        return ways().over(from, moves, wanted, unwanted, most, WORTH, then).get();
    }

    private WayToBalls.Found over(Pose from, int most) {
        return over(from, Twist.ZERO, most, Collections.emptyList());
    }

    /** The balls that get into the intake while the robot goes along a way, in this order. It must not touch anything meanwhile. */
    private List<SeenBall> taken(String what, WayToBalls.Found way) {
        return taken(what, way, BEFORE);
    }

    /** @param before a ball gets in if it is no further than so many inches in front of the intake */
    private List<SeenBall> taken(String what, WayToBalls.Found way, double before) {
        List<SeenBall> all = new ArrayList<>(wanted), in = new ArrayList<>();
        all.addAll(unwanted);
        PathSample at = new PathSample();
        for (double s = 0; s <= way.path.length(); s += 0.25) {
            way.path.sample(s, at);
            Pose place = new Pose(at.x, at.y, at.heading);
            for (Obstacle o : things) {
                if (s > 8) assertTrue(what + ": touches the " + o.name + " at " + place, o.clearance(place, length, width) > 0.1);
            }
            double c = Math.cos(at.heading + faces()), n = Math.sin(at.heading + faces()), reach = reach();
            for (SeenBall b : all) {
                double dx = b.x - at.x, dy = b.y - at.y, ahead = dx * c + dy * n - reach, aside = Math.abs(dy * c - dx * n), r = b.kind.thick / 2;
                boolean isIn = unwanted.contains(b) ? ahead > -INSIDE && Math.hypot(Math.max(0, ahead), Math.max(0, aside - intake / 2)) < r
                        : ahead > -INSIDE && ahead < before && aside < intake / 2;
                if (isIn && !in.contains(b)) in.add(b);
            }
        }
        return in;
    }

    /** The balls on a way that the robot pushes with its frame before they get to its intake, also while it turns on the spot. */
    private List<SeenBall> pushed(Pose from, WayToBalls.Found way) {
        return pushed(from, way, way.balls);
    }

    private List<SeenBall> pushed(Pose from, WayToBalls.Found way, List<SeenBall> of) {
        List<SeenBall> left = new ArrayList<>(of), away = new ArrayList<>();
        PathSample at = new PathSample();
        double heading = from.heading;
        for (Path leg : way.path.legs()) {
            double turn = Angles.wrap(leg.start().heading - heading);
            for (int i = 0; i < 40; i++) pushes(new Pose(leg.start().x, leg.start().y, heading + turn * i / 40), left, away);
            for (double s = 0; s <= leg.length(); s += 0.25) {
                leg.sample(s, at);
                pushes(new Pose(at.x, at.y, at.heading), left, away);
            }
            heading = leg.end().heading;
        }
        return away;
    }

    private void pushes(Pose robot, List<SeenBall> left, List<SeenBall> away) {
        double c = Math.cos(robot.heading + faces()), n = Math.sin(robot.heading + faces()), side = (faces % 180 == 0 ? width : length) / 2;
        for (int i = left.size() - 1; i >= 0; i--) {
            SeenBall b = left.get(i);
            double dx = b.x - robot.x, dy = b.y - robot.y, ahead = dx * c + dy * n - reach(), aside = Math.abs(dy * c - dx * n);
            if (ahead > -INSIDE && aside < intake / 2) { // in front of its intake, or in there
                if (ahead < BEFORE) left.remove(i);
                continue;
            }
            double gap = Math.hypot(Math.max(0, Math.abs(ahead + reach()) - reach()), Math.max(0, aside - side)) - b.kind.thick / 2;
            if (gap > -0.3) continue;
            left.remove(i);
            away.add(b);
        }
    }

    private double faces() {
        return Math.toRadians(faces);
    }

    private double reach() {
        return (faces % 180 == 0 ? length : width) / 2;
    }

    private static final List<SeenBall> NONE = Collections.emptyList();

    @Test
    public void drivesOverThreeInARowWithoutAStop() {
        SeenBall first = pollen(-15, -45), second = pollen(-3, -43), third = pollen(10, -46.5);
        WayToBalls.Found way = over(Pose.of(-40, -45, 0), 4);
        assertEquals(3, way.many);
        assertEquals(Arrays.asList(first, second, third), taken("three in a row", way));
        assertEquals(1, way.path.legs().size());
        assertEquals(0, way.waits, 0);
        assertTrue(way.seconds + " s", way.seconds < 2.5);
        assertEquals(3, way.ballsLeft(0, NONE));
        assertEquals(1, way.ballsLeft(way.at.get(1) + 0.1, NONE));
        assertEquals(way.at.get(2), way.next(way.at.get(1) + 0.1, NONE), 0);
        assertEquals(Double.POSITIVE_INFINITY, way.next(way.path.length(), NONE), 0);
        assertEquals(way.seconds, way.secondsLeft(0), 0.01);
        assertTrue(way.secondsLeft(way.at.get(1)) < 0.6 * way.seconds);
        assertEquals(0, way.secondsLeft(way.path.length()), 0.01);

        // Backwards would be shorter, but its intake is in front. One with the intake behind doesn't turn.
        Path turned = over(Pose.of(-40, -45, 180), 4).path;
        assertEquals(0, turned.end().headingDegrees(), 15);
        faces = 180;
        assertEquals(180, Math.abs(over(Pose.of(-40, -45, 180), 4).path.start().headingDegrees()), 1);
        assertEquals(3, taken("with the intake behind", over(Pose.of(-40, -45, 180), 4)).size());
        faces = 90;
        assertEquals(3, taken("with the intake on the left", over(Pose.of(-40, -45, 180), 4)).size());
    }

    /** How many inches a ball is beside the middle of the intake when the robot has come so far along a way. */
    private double beside(WayToBalls.Found way, double inches, SeenBall ball) {
        PathSample at = new PathSample();
        way.path.sample(inches, at);
        return Math.abs((ball.y - at.y) * Math.cos(at.heading + faces()) - (ball.x - at.x) * Math.sin(at.heading + faces()));
    }

    /**
     * There is room for two more. One lies right ahead, then come two side by side, and further on one lies alone. Whichever of those two the robot
     * takes, the other one may get in as well. So it takes the one that lies alone, although that takes a little longer.
     */
    @Test
    public void risksNoBallTooManyToSaveAMoment() {
        for (double far : new double[] {55, 60}) {
            for (double left : new double[] {10, 15}) {
                wanted.clear();
                SeenBall ahead = pollen(16, 0);
                pollen(38, -1.4);
                pollen(38, -4.2);
                SeenBall alone = pollen(far, left);
                assertEquals(Arrays.asList(ahead, alone), over(Pose.of(0, 0, 0), 2).balls);
            }
        }
    }

    /** One a little to the left, the next one a little to the right. It doesn't weave from one to the other, because its intake is wide enough. */
    @Test
    public void drivesStraightOverARow() {
        for (double apart : new double[] {6, 7, 7.8, 8.4, 9.5}) {
            wanted.clear();
            for (int i = 0; i < 4; i++) pollen(-12 + apart * i, i % 2 == 0 ? -42.8 : -47.2);
            pollen(-12 + 5 * apart, -36);
            pollen(-12 + 5 * apart, -54);
            WayToBalls.Found way = over(Pose.of(-40, -45, 0), 4);
            String what = apart + " in apart";
            assertEquals(what, wanted.subList(0, 4), taken(what, way));
            for (int i = 0; i < 4; i++) assertEquals(what, 2.2, beside(way, way.at.get(i), wanted.get(i)), 0.3);
            assertEquals(what, 1, way.path.legs().size());
            assertTrue(what + ": " + way.seconds + " s", way.seconds < 1.3 + 3 * apart / 30);
        }
    }

    /** The last two lie side by side. Straight on, it would get one of them with the end of its intake, or not. So it moves aside before. */
    @Test
    public void getsNoneWithTheEndOfItsIntakeIfItCanHelpIt() {
        pollen(-12, -45);
        pollen(-2, -45);
        SeenBall left = pollen(22, -47), right = pollen(22, -50);
        WayToBalls.Found way = over(Pose.of(-40, -45, 0), 4);
        assertEquals(4, taken("two side by side", way).size());
        for (SeenBall b : Arrays.asList(left, right)) {
            double beside = beside(way, way.at.get(3), b);
            assertTrue(beside + " in beside the middle", beside < 3.7);
        }

        // With room for only one more, it would touch the other one with the end of its intake. So it takes one that lies alone.
        SeenBall alone = pollen(36, -35);
        way = over(Pose.of(-40, -45, 0), 3);
        assertEquals(Arrays.asList(wanted.get(0), wanted.get(1), alone), taken("one more", way));
        for (double s = 0; s <= way.path.length(); s += 0.25) {
            for (SeenBall b : Arrays.asList(left, right)) {
                double dx = b.x - way.path.poseAt(s / way.path.length()).x;
                if (Math.abs(dx) < 11) assertTrue("it touches one " + s + " in further on", beside(way, s, b) > INTAKE / 2 + 0.7);
            }
        }
    }

    /** The quickest way over both would get the second one with the end of its intake. So it comes from another side. */
    @Test
    public void takesHalfASecondMoreToGetABallWithTheMiddle() {
        pollen(-31.2, -55.3);
        pollen(-29.5, -64.1);
        for (double heading : new double[] {120, 137, 150}) {
            WayToBalls.Found way = over(Pose.of(-3.3, -41.3, heading), 4);
            assertEquals(2, taken("both", way).size());
            for (int i = 0; i < 2; i++) assertTrue("ball " + i + " from " + heading, beside(way, way.at.get(i), way.balls.get(i)) < 3.5);
        }
    }

    /** The last one that it may have, and two more right behind. It has to stop there instead of rolling on. */
    @Test
    public void stopsBehindTheLastOneThatItMayHave() {
        for (int i = 0; i < 6; i++) pollen(-15 + 7 * i, -45);
        for (int most = 1; most <= 5; most++) {
            WayToBalls.Found way = over(Pose.of(-40, -45, 0), most);
            assertEquals(wanted.subList(0, most), taken(most + " of six in a row", way));
        }
        WayToBalls.Found all = over(Pose.of(-40, -45, 0), 6), five = over(Pose.of(-40, -45, 0), 5);
        double end = all.path.end().x - wanted.get(5).x, ends = five.path.end().x - wanted.get(4).x;
        assertTrue("with nothing behind it, it rolls on: " + end + " and " + ends, end > ends + 3);
    }

    /** It has a way over four of them. Then one more turns up in between, and now it has four before it gets to the last one. */
    @Test
    public void knowsWhereItHasToStopIfOneMoreTurnsUp() {
        for (int i = 0; i < 4; i++) pollen(-15 + 7 * i + (i == 3 ? 7 : 0), -45);
        WayToBalls ways = ways();
        WayToBalls.Found way = over(Pose.of(-40, -45, 0), 4);
        assertEquals("nobody else lies there", Double.MAX_VALUE, ways.endsBefore(way, 0, 100, wanted, 4), 0);
        pollen(-60, -45);
        pollen(-5, -36);
        assertEquals("one lies behind it, and one beside its way", Double.MAX_VALUE, ways.endsBefore(way, 0, 100, wanted, 4), 0);
        SeenBall last = wanted.get(3), more = pollen(6, -45);
        assertEquals("there is room for all of them", Double.MAX_VALUE, ways.endsBefore(way, 0, 100, wanted, 5), 0);
        double has = more.x - LENGTH / 2 + 1.5 + 40, touches = last.x - LENGTH / 2 - 1.4 + 40;
        for (double from : new double[] {0, 7.3, 21, has - 0.4}) {
            double ends = endsBefore(ways, way, from, 4);
            assertTrue(ends + " in, it has four after " + has, ends > has - 0.05);
            assertTrue(ends + " in, it touches the next one after " + touches, ends < touches - 0.9);
        }
        assertEquals("that is still far away", Double.MAX_VALUE, ways.endsBefore(way, 0, has - 5, wanted, 4), 0);
        List<SeenBall> others = Arrays.asList(wanted.get(4), wanted.get(5), last);
        assertEquals("it has them already", touches - 0.9, ways.endsBefore(way, has + 1, 100, others, 0), 1);
        assertEquals("and is about to touch the next one", touches - 0.5, ways.endsBefore(way, touches - 0.5, 100, others, 0), 0);
        reaches = 3;
        double ends = endsBefore(ways(), way, 0, 4);
        assertTrue(ends + " in, long flaps would touch the next one after " + (touches - 1.6), ends > has - 1.05 && ends < touches - 1.6 - 0.9);

        // Now the last one lies right behind that. It can't stop before it has the fourth one.
        last.starts(more.x + 3, -45, 0.3);
        for (double from : new double[] {0, 7.3, 21, 32}) assertEquals(has, endsBefore(ways, way, from, 4), 0.05);
        assertEquals("the fourth one has just got in", has - 0.4, endsBefore(ways, way, has - 0.4, 4), 0);
    }

    /** Where it has to stop when it is so far along a way that goes straight on from (-40, -45). By then it has those that its front has passed. */
    private double endsBefore(WayToBalls ways, WayToBalls.Found way, double from, int most) {
        List<SeenBall> left = new ArrayList<>(wanted);
        left.removeIf(b -> b.y == -45 && b.x > -40 && b.x < from - 40 + LENGTH / 2);
        return ways.endsBefore(way, from, 100, left, most - (wanted.size() - left.size()));
    }

    /** The nearest three, and then there are two that it could take as the fourth one. Right behind the nearer one lies another, touching it. */
    @Test
    public void takesALastOneThatHasNoOtherBehindIt() {
        for (int i = 0; i < 3; i++) pollen(-20 + 9 * i, -45);
        SeenBall near = pollen(8, -42), behind = pollen(10.6, -41), alone = pollen(14, -50);
        List<SeenBall> took = taken("three, and one more", over(Pose.of(-40, -45, 0), 4));
        assertEquals("the one without another behind it", Arrays.asList(wanted.get(0), wanted.get(1), wanted.get(2), alone), took);
        assertFalse(took.contains(near) || took.contains(behind));

        // With room for two more it takes both, and if there is no other one, it risks that.
        assertTrue(taken("five", over(Pose.of(-40, -45, 0), 5)).containsAll(Arrays.asList(near, behind)));
        wanted.remove(alone);
        assertEquals(4, over(Pose.of(-40, -45, 0), 4).many);
    }

    /** One lies right in front of its intake, a little to the left. It doesn't aim at that any more, because it gets it anyway. */
    @Test
    public void goesStraightOnForABallThatItAlmostHas() {
        SeenBall near = pollen(-30, -42), far = pollen(0, -45);
        WayToBalls.Found way = over(Pose.of(-40, -45, 0), 4);
        assertEquals(Arrays.asList(near, far), taken("almost there", way));
        PathSample at = new PathSample();
        for (double s = 0; s < way.at.get(0); s += 0.25) {
            way.path.sample(s, at);
            assertEquals("degrees", 0, Math.toDegrees(at.heading), 3);
            assertEquals("inches aside", -45, at.y, 0.5);
        }
        assertTrue(way.seconds + " s", way.seconds < 1.5);
    }

    /** Balls that lie at the wall. The robot has to stop there and wait for them. */
    @Test
    public void takesBallsAtTheWall() {
        for (int i = 0; i < 4; i++) pollen(69.2, -50 + 2.9 * i);
        WayToBalls.Found way = over(Pose.of(44, -12.75, 180), 4);
        assertEquals(4, way.many);
        assertEquals(4, way.balls.size());
        assertTrue(way.waits + " s", way.waits > 0.3 && way.waits < 1);
        double left = Game.FIELD_WALL - way.path.end().x - LENGTH / 2;
        assertTrue(left + " in to the wall", left > 0.2 && left < 1.5);
        assertEquals("all but the last inch", 4, taken("at the wall", way, 1.2).size());

        // In a GARDEN they lie right in the corner, where the last one is too far aside. Along the wall, too.
        wanted.clear();
        for (int i = 0; i < 4; i++) pollen(69.2, -69.2 + 2.9 * i);
        way = over(Pose.of(44, -12.75, 180), 4);
        assertEquals(3, way.many);
        assertFalse(way.balls.contains(wanted.get(0)));
    }

    @Test
    public void leavesWhatIsTooFarAway() {
        pollen(-45, -45);
        pollen(-36, -44);
        pollen(60, 55);
        assertEquals("the third one takes longer than 3 seconds", 2, over(Pose.of(-62, -45, 0), 4).many);
        wanted.subList(0, 2).clear();
        assertEquals("but it goes there if there is no other one", 1, over(Pose.of(-62, -45, 0), 4).many);
        assertNull(over(Pose.of(-62, -45, 0), 0));
        wanted.clear();
        assertNull(over(Pose.of(-62, -45, 0), 4));
    }

    /** Of two that are equally far away, it takes the one first that is further away from where it goes afterwards. */
    @Test
    public void endsWhereItGoesOn() {
        SeenBall left = pollen(-20, 57), right = pollen(20, 57);
        Pose from = Pose.of(0, 50, 90);
        for (int side : new int[] {1, -1}) {
            WayToBalls.Found way = over(from, Twist.ZERO, 4, Collections.singletonList(new Pose(60 * side, 40, Double.NaN)));
            assertEquals(side == 1 ? left : right, way.balls.get(0));
            assertEquals(2, way.many);
        }
    }

    /** Afterwards it may go to one of several places. The one counts that it reaches soonest from where its way ends. */
    @Test
    public void endsCloseToOneOfSeveralPlaces() {
        SeenBall left = pollen(-20, 57), right = pollen(20, 57);
        Pose far = Pose.of(60, -60, 0);
        for (int side : new int[] {1, -1}) {
            Pose close = Pose.of(45 * side, 40, 90);
            for (List<Pose> places : Arrays.asList(Arrays.asList(far, close), Arrays.asList(close, far))) {
                WayToBalls.Found way = over(Pose.of(0, 50, 90), Twist.ZERO, 4, places);
                assertEquals(side == 1 ? left : right, way.balls.get(0));
                assertEquals(2, way.many);
            }
        }
    }

    /** The place is as far from the one ball as from the other. But at the last one, the robot faces to where it has to face there. */
    @Test
    public void endsAsItHasToFaceThere() {
        SeenBall left = pollen(-20, 57), right = pollen(20, 57);
        for (double faces : new double[] {0, 180}) {
            WayToBalls.Found way = over(Pose.of(0, 45, 90), Twist.ZERO, 4, Collections.singletonList(Pose.of(0, 20, faces)));
            assertEquals("if it has to face " + faces, faces == 0 ? left : right, way.balls.get(0));
            assertEquals(2, way.many);
        }
    }

    /** NECTAR in front of the POLLEN: the robot must not take it, so it comes from another side. */
    @Test
    public void goesAroundWhatItMustNotTake() {
        SeenBall ball = pollen(-10, -45);
        assertEquals(1, over(Pose.of(-40, -45, 0), 4).path.legs().size());
        nectar(-15, -45);
        WayToBalls.Found way = over(Pose.of(-40, -45, 0), 4);
        assertEquals(Collections.singletonList(ball), taken("around the NECTAR", way));
        // A ring of them, and nobody gets in.
        for (int i = 0; i < 8; i++) nectar(-10 + 5 * Math.cos(i * Math.PI / 4), -45 + 5 * Math.sin(i * Math.PI / 4));
        assertNull(over(Pose.of(-40, -45, 0), 4));
    }

    /** The quickest way would push the NECTAR away with a corner of its frame. A little later, it can get the POLLEN without touching that. */
    @Test
    public void leavesAloneWhatItMustNotTakeIfThatIsAlmostAsQuick() {
        SeenBall ball = pollen(9, -48.9);
        nectar(8.8, -39.2);
        for (double heading : new double[] {-90, -117, -135}) {
            Pose from = Pose.of(-41.8, -47, heading);
            WayToBalls.Found way = over(from, 1);
            assertEquals(Collections.singletonList(ball), taken("past a NECTAR", way));
            assertEquals("it began at " + heading, NONE, pushed(from, way, unwanted));
        }
    }

    /** Right beside a ball at the wall there is something else. So the robot gets the ball with one side of its intake. */
    @Test
    public void takesABallWithOneSideOfItsIntake() {
        SeenBall ball = pollen(69.2, -40);
        Pose from = Pose.of(40, -30, 0);
        WayToBalls.Found way;
        for (int side = -1; side <= 1; side += 2) {
            unwanted.clear();
            nectar(68.8, ball.y + 6 * side);
            way = over(from, 4);
            assertNotNull("beside a NECTAR", way);
            assertEquals(Collections.singletonList(ball), taken("beside a NECTAR", way, 1.2));
            assertTrue("it leaves that one alone", pushed(from, way).isEmpty());
            assertTrue("it keeps away from that one: " + way.path.end(), side * (ball.y - way.path.end().y) > 1.5);
        }
        nectar(68.8, ball.y - 6);
        assertNull("one on each side", over(from, 4));

        // It doesn't even push the other one with its frame if it can help it, but goes no further aside than it has to.
        for (double beside : new double[] {5.5, 6, 6.5, 7}) {
            unwanted.clear();
            nectar(68.8, ball.y + beside);
            way = over(Pose.of(40, ball.y, 0), 4);
            double room = ball.y + beside - 1.8 - (way.path.end().y + WIDTH / 2);
            assertTrue("a NECTAR " + beside + " in beside it is " + room + " in away from its frame", room > 0 && room < 0.8);
        }

        unwanted.clear();
        wanted.clear();
        ball = pollen(69.2, 15.9);
        way = over(Pose.of(40, 20, 0), 4);
        assertNotNull("beside a FLOWER", way);
        assertEquals(Collections.singletonList(ball), taken("beside a FLOWER", way, 1.2));
    }

    /** Another robot stands right behind a ball, or on the way to it. */
    @Test
    public void staysAwayFromOtherRobots() {
        SeenBall ball = pollen(-45, 0);
        Pose from = Pose.of(-45, -55, 90);
        things.add(Obstacle.circle("robot", -45, -22, 9.5));
        assertEquals(Collections.singletonList(ball), taken("behind a robot", over(from, 4)));
        things.add(Obstacle.circle("robot", -45, 21, 9.5));
        assertEquals(Collections.singletonList(ball), taken("between two robots", over(from, 4)));
        things.add(Obstacle.circle("robot", -33, 0, 9.5));
        things.add(Obstacle.circle("robot", -57, 0, 9.5));
        assertNull(over(from, 4));
    }

    @Test
    public void seesWhenItsWayIsNoGoodAnyMore() {
        SeenBall first = pollen(-15, -45), second = pollen(5, -45);
        WayToBalls ways = ways();
        WayToBalls.Found way = over(Pose.of(-40, -45, 0), 4);
        assertTrue(ways.isStillGood(way, 0, wanted, unwanted));
        first.starts(-15, -42.5, 0.3);
        assertTrue("2.5 inches aside, it still gets into the intake", ways.isStillGood(way, 0, wanted, unwanted));
        first.starts(-15, -39.5, 0.3);
        assertFalse(ways.isStillGood(way, 0, wanted, unwanted));
        assertTrue("it has that one already", ways.isStillGood(way, way.at.get(0) + 1, wanted, unwanted));
        second.starts(11, -45, 0.3);
        assertFalse("it has rolled away", ways.isStillGood(way, way.at.get(0) + 1, wanted, unwanted));
        second.starts(5, -45, 0.3);
        assertFalse("somebody else has it", ways.isStillGood(way, way.at.get(0) + 1, Collections.singletonList(first), unwanted));
        nectar(-2, -45);
        assertFalse(ways.isStillGood(way, way.at.get(0) + 1, wanted, unwanted));
        unwanted.clear();
        nectar(-30, -45);
        assertTrue("that is behind it", ways.isStillGood(way, way.at.get(0) + 1, wanted, unwanted));
    }

    /** The robot stops right behind this ball, because the wall is near. Then somebody pushes the ball to the wall, where that way doesn't reach. */
    @Test
    public void seesWhenABallIsBeyondTheEndOfItsWay() {
        double wall = Game.FIELD_WALL;
        for (boolean stops : new boolean[] {true, false}) {
            wanted.clear();
            SeenBall ball = pollen(stops ? wall - 5 : wall - 12, -45);
            WayToBalls.Found way = over(Pose.of(35, -45, 0), 4);
            assertEquals(stops, way.waits > 0);
            assertTrue(ways().isStillGood(way, 0, wanted, unwanted));
            ball.starts(ball.x + 1.5, -45, 0.3);
            assertTrue("it still gets that far", ways().isStillGood(way, 0, wanted, unwanted));
            ball.starts(ball.x + 2.1, -45, 0.3);
            assertEquals(!stops, ways().isStillGood(way, 0, wanted, unwanted));
            reaches = 2.5;
            assertTrue("long flaps still touch it", ways().isStillGood(way, 0, wanted, unwanted));
            reaches = 0;
        }
    }

    @Test
    public void seesABallOnItsWay() {
        pollen(10, -45);
        WayToBalls ways = ways();
        WayToBalls.Found way = over(Pose.of(-40, -45, 0), 4);
        List<SeenBall> more = Collections.singletonList(ball(Biobuzz.POLLEN, -10, -45 + INTAKE / 2 - 0.5));
        assertTrue(ways.passesOver(way, 0, 40, more));
        assertFalse("that is still far away", ways.passesOver(way, 0, 15, more));
        assertTrue(ways.passesOver(way, 10, 15, more));
        assertFalse("it is behind it", ways.passesOver(way, 30, 40, more));
        assertFalse(ways.passesOver(way, 0, 40, Collections.emptyList()));
        more.get(0).starts(-10, -45 + INTAKE / 2 + 0.5, 0.3);
        assertFalse("it is beside its intake", ways.passesOver(way, 0, 40, more));
    }

    /** A ball that a camera has seen rolling for half a second. Now, at the time 0, it is there and still goes so fast, in in/s. */
    private static SeenBall rolling(double x, double y, double vx, double vy) {
        double speed = Math.hypot(vx, vy);
        SeenBall b = new SeenBall(Biobuzz.POLLEN, -0.5, 70.67);
        for (int i = 10; i >= 0; i--) {
            double before = i * 0.05, way = before * (1 + 15 * before / 2 / speed);
            if (i == 10) b.starts(x - way * vx, y - way * vy, 0.3);
            b.goesOnUntil(-before);
            b.isAt(x - way * vx, y - way * vy, 1, 0, 0.3, 0.3);
        }
        return b;
    }

    /** One of them still rolls to its place. So it fetches the other one first, no matter which. */
    @Test
    public void takesBallsFirstThatLieStill() {
        for (int side : new int[] {1, -1}) {
            wanted.clear();
            SeenBall lies = pollen(20 * side, 45), rolls = rolling(-50 * side, 45, 30 * side, 0);
            wanted.add(rolls);
            assertEquals("it stops at", -20 * side, rolls.stopsAtX(), 2);
            assertEquals("seconds", 1.5, rolls.comesIn(0), 0.15);
            WayToBalls.Found way = over(Pose.of(0, 38, 90), 4);
            assertEquals(Arrays.asList(lies, rolls), way.balls);
            assertEquals("it doesn't have to wait then", Double.MAX_VALUE, way.waitsFor(0, 0, 14), 0);
        }
    }

    /** It would be there before the ball. So it stops a little in front of the place where that will stop. */
    @Test
    public void waitsForABallThatStillRolls() {
        SeenBall first = pollen(-20, -45), rolls = rolling(-5, 0, 0, -36);
        wanted.add(rolls);
        assertEquals("it stops at", -43, rolls.stopsAtY(), 2.5);
        double comes = rolls.comesIn(0);
        assertEquals("seconds", 1.9, comes, 0.15);
        WayToBalls.Found way = over(Pose.of(-40, -45, 0), 4);
        assertEquals(Arrays.asList(first, rolls), way.balls);
        assertTrue(way.seconds + " s", way.seconds > comes && way.seconds < comes + 0.6);
        double waits = way.waitsFor(0, 0, 14);
        assertEquals(way.at.get(1) - 14, waits, 0);
        assertTrue("it takes the first one meanwhile", waits > way.at.get(0));
        assertEquals("once it is even further, it stops at once", way.at.get(1) - 5, way.waitsFor(way.at.get(1) - 5, 0, 14), 0);
        assertEquals(waits, way.waitsFor(waits, comes / 2, 14), 0);
        assertEquals("then the ball is there", Double.MAX_VALUE, way.waitsFor(waits, comes, 14), 0);
        assertEquals("it has that one", Double.MAX_VALUE, way.waitsFor(way.at.get(1) + 1, 0, 14), 0);
        // Whoever is further away needs longer than the ball.
        assertEquals(Double.MAX_VALUE, way.waitsFor(0, comes - (way.secondsLeft(0) - way.secondsLeft(way.at.get(1))) + 0.01, 14), 0);
    }

    /** While it works out a way, it goes on along its old one. Together they still take the same balls in, only later. */
    @Test
    public void goesOnFromItsOldWay() {
        SeenBall near = pollen(-5, 48), far = pollen(14, 41);
        Pose is = Pose.of(-45, 45.3, 0);
        double takes = 0.15, speed = 40;
        Lead lead = Lead.on(Path.from(-50, 45, 0).lineTo(40, 45).build(), 5, 5 + speed * takes, is, speed);
        WayToBalls.Found way = over(lead.end, lead.velocity, 4, Collections.emptyList()), all = way.after(lead, takes);
        double more = all.path.length() - way.path.length();
        assertEquals(speed * takes, more, 0.1);
        assertEquals(0, all.path.start().distanceTo(is), 1e-6);
        assertEquals(Arrays.asList(near, far), all.balls);
        assertEquals(all.balls, taken("the whole way", all));
        assertEquals(way.seconds + takes, all.seconds, 1e-9);
        assertEquals(way.many, all.many);
        assertEquals(way.waits, all.waits, 0);
        assertEquals("it has just begun", all.seconds, all.secondsLeft(0), 1e-9);
        assertEquals("half of the old way is left", way.seconds + takes / 2, all.secondsLeft(more / 2), 0.02);
        assertEquals(way.next(0, NONE) + more, all.next(0, NONE), 0.1);
        for (int i = 0; i < 2; i++) {
            Pose before = way.path.poseAt(way.at.get(i) / way.path.length()), now = all.path.poseAt(all.at.get(i) / all.path.length());
            assertEquals("where it gets ball " + i, 0, before.distanceTo(now), 0.2);
        }
        for (double inches = 0; inches < way.path.length(); inches += 2) {
            assertEquals(way.secondsLeft(inches), all.secondsLeft(inches + more), 0.03);
            assertEquals(way.ballsLeft(inches, NONE), all.ballsLeft(inches + more, NONE));
        }
        assertTrue(ways().isStillGood(all, 0, wanted, unwanted));
        near.starts(-5, 53, 0.3);
        assertFalse("the near one has rolled away", ways().isStillGood(all, 0, wanted, unwanted));
        assertTrue("but it has that one already", ways().isStillGood(all, all.at.get(0) + 1, wanted, unwanted));
    }

    /** How many inches the robot's front edge is past a ball when it has come so far along a way. */
    private double past(WayToBalls.Found way, double inches, SeenBall ball) {
        PathSample at = new PathSample();
        way.path.sample(inches, at);
        return reach() - (ball.x - at.x) * Math.cos(at.heading + faces()) - (ball.y - at.y) * Math.sin(at.heading + faces());
    }

    /** A ball may lie a little further away than it seems. So the robot goes 1.5 inches further than its intake needs to get hold of it. */
    @Test
    public void goesFarEnoughPastEachBall() {
        SeenBall ball = pollen(-10, -45);
        for (double its : new double[] {1.7, 1, 0, -1.5}) {
            reaches = its;
            WayToBalls.Found way = over(Pose.of(-40, -45, 0), 4);
            double at = way.at.get(0), counts = Math.min(0, its); // so many inches ahead of the front edge, the ball counts as in
            assertEquals("the robot itself always goes that far", 1.5 - counts, past(way, at, ball), 0.1);
            assertEquals("there is room to stop", at + 4, way.path.length(), 0.1);

            // This one has just got in, as far as the robot knows. So it goes on to where that is certain. An intake that reaches further needs less.
            List<SeenBall> has = Collections.singletonList(ball);
            double now = at - past(way, at, ball) - counts, on = its > 0 ? 0.5 : 1.5;
            assertEquals(now + on, ways().past(way, now, has), 0.1);
            assertEquals(now + on, ways().past(way, now + 0.4, has), 0.1);
            assertEquals("it is there", now + 1.8, ways().past(way, now + 1.8, has), 0);
            assertEquals("it doesn't have that one yet", now, ways().past(way, now, NONE), 0);
            assertEquals("it got in long before that", now - 5, ways().past(way, now - 5, has), 0);
        }
    }

    /** At a wall there is no room for that. The way ends there. */
    @Test
    public void goesNoFurtherThanTheWall() {
        SeenBall ball = pollen(-69, 5);
        WayToBalls.Found way = over(Pose.of(-45, 5, 180), 4);
        double end = way.path.length();
        assertEquals(1, past(way, end, ball), 0.1);
        assertEquals(end, ways().past(way, end - 1, Collections.singletonList(ball)), 0);
        assertEquals("it has stopped a little later", end + 0.1, ways().past(way, end + 0.1, Collections.singletonList(ball)), 0);
    }

    /** This one lies at a wall, right beside a FLOWER. No robot gets there itself, but an intake that reaches out in front of it does. */
    @Test
    public void anIntakeThatReachesFurtherGetsMore() {
        SeenBall ball = pollen(-68.7, -30);
        assertNull(over(Pose.of(-45, -40, 180), 4));
        reaches = 1.5;
        WayToBalls.Found way = over(Pose.of(-45, -40, 180), 4);
        double past = past(way, way.at.get(0), ball);
        assertTrue(past + " in past it", past < 0 && past > -1.6);
        assertTrue("it has to wait there", way.waits > 0);
        // At the wall alone, the robot itself gets an inch past the ball. That is enough for such an intake, but not quite for one that reaches less.
        wanted.clear();
        ball = pollen(-69, 5);
        double further = over(Pose.of(-45, 5, 180), 4).seconds;
        reaches = 0;
        assertTrue(over(Pose.of(-45, 5, 180), 4).seconds > further + 0.1);
    }

    /** The robot can't get above this one if it aims at it. With one side of its intake it gets there, so it doesn't stop short of it. */
    @Test
    public void takesItWithOneSideIfItGetsFurtherThatWay() {
        SeenBall ball = pollen(-68.1, -33);
        for (double its : new double[] {0, 1.5}) {
            reaches = its;
            WayToBalls.Found way = over(Pose.of(-45, -40, 180), 4);
            assertEquals("it reaches " + its, 1.5, past(way, way.at.get(0), ball), 0.1);
            assertTrue(beside(way, way.at.get(0), ball) > 1);
        }
    }

    /**
     * If its intake sits further back, the front edge of the robot goes further. With long flaps, it touches what lies in front of the robot. No ball
     * may be there that isn't for this robot.
     */
    @Test
    public void otherBallsStayOutOfItsIntake() {
        SeenBall ball = pollen(-10, -45), other = nectar(-5.6, -45);
        for (double its : new double[] {-2, 0, 3}) {
            reaches = its;
            WayToBalls.Found way = over(Pose.of(-40, -45, 0), 4);
            assertEquals(1.5 - Math.min(0, its), past(way, way.at.get(0), ball), 0.2);
            double touches = Math.max(other.kind.thick / 2, its);
            for (double s = 0; s <= way.path.length(); s++) {
                boolean isAhead = past(way, s, other) < -touches || past(way, s, other) > LENGTH + other.kind.thick / 2;
                assertTrue("it is there after " + s + " in", isAhead || beside(way, s, other) > (INTAKE + other.kind.thick) / 2);
            }
        }
    }

    /** From one side, the robot would have to stop right above the ball, because the HIVE stands behind it. So it takes another one. */
    @Test
    public void goesWhereItGetsFarEnough() {
        SeenBall ball = pollen(-11, 13.6);
        WayToBalls.Found way = over(Pose.of(-29.6, 21.8, 0), 4);
        assertEquals(1.5, past(way, way.at.get(0), ball), 0.1);
        assertTrue(way.seconds + " s", way.seconds < 2);

        // There is no such side for this one, right beside the foot of the HIVE. So that costs something, and the robot takes others first.
        wanted.clear();
        SeenBall beside = pollen(-21.5, 23.7);
        way = over(Pose.of(-50, 23.7, 0), 4);
        assertTrue(past(way, way.at.get(0), beside) < 1);
    }

    /** Of two that it takes at once, one lies an inch further away. It goes far enough past that one, too. */
    @Test
    public void goesFarEnoughPastBothOfThem() {
        SeenBall one = pollen(-10, -43), other = pollen(-8.8, -47);
        WayToBalls.Found way = over(Pose.of(-40, -45, 0), 4);
        assertEquals(2, way.many);
        for (SeenBall ball : Arrays.asList(one, other)) assertTrue(past(way, way.at.get(way.balls.indexOf(ball)), ball) > 1.4);
    }

    /** The robot has got one of them by the way, long before it would come to it. */
    @Test
    public void knowsWhichOfThemItHasAlready() {
        SeenBall first = pollen(-15, -45), second = pollen(-3, -43), third = pollen(10, -46.5);
        WayToBalls.Found way = over(Pose.of(-40, -45, 0), 4);
        List<SeenBall> has = Collections.singletonList(second);
        assertEquals(2, way.ballsLeft(0, has));
        assertEquals("it has passed both places", 1, way.ballsLeft(way.at.get(1) + 0.1, has));
        assertEquals("the second one doesn't count twice", 1, way.ballsLeft(way.at.get(0) + 0.1, has));
        assertEquals(0, way.ballsLeft(0, Arrays.asList(third, second, first)));
        assertEquals(way.at.get(0), way.next(0, has), 0);
        assertEquals(way.at.get(2), way.next(way.at.get(0) + 0.1, has), 0);
    }

    /** Where it can look for balls, it goes on the same kind of way. */
    @Test
    public void goesWhereItCanLook() {
        WayToBalls ways = ways();
        nectar(-20, -45);
        Pose there = Pose.of(20, -45, 0);
        WayToBalls.Found way = ways.to(there, Pose.of(-50, -45, 0), Twist.ZERO, WayToBalls.around(unwanted));
        assertTrue(taken("on its way to look", way).isEmpty());
        assertEquals(0, way.path.end().distanceTo(there), 0.1);
        assertEquals(0, way.ballsLeft(0, NONE));
        assertTrue(way.seconds > 1 && way.seconds < 3);
        assertNull(ways.to(Pose.of(23, -68, 0), Pose.of(-50, -45, 0), Twist.ZERO, Collections.emptyList()));
    }

    /** Robots of any size, anywhere, on the move, among balls that lie in groups. */
    @Test
    public void takesWhatItSaysInAnyScene() {
        int scenes = 0, none = 0, balls = 0, missed = 0, wrong = 0, away = 0, others = 0;
        for (int seed = 1; seed <= 150; seed++) {
            Random random = new Random(seed * 7919L);
            wanted.clear();
            unwanted.clear();
            length = 14 + 4 * random.nextDouble();
            width = 14 + 4 * random.nextDouble();
            intake = width - 4;
            faces = 90 * random.nextInt(4);
            if (faces % 180 != 0) intake = length - 4;
            Pose from = new Pose(-58 + 116 * random.nextDouble(), -58 + 116 * random.nextDouble(), 2 * Math.PI * random.nextDouble());
            boolean free = true;
            for (Obstacle o : things) free &= !o.touches(from, length, width, 1);
            if (!free) continue;
            for (int i = 0; i < 28; i++) put(random, wanted, Biobuzz.POLLEN, i % 2 == 0, from);
            for (int i = 0; i < 6; i++) put(random, unwanted, Biobuzz.RED_NECTAR, true, from);
            double speed = 40 * random.nextDouble(), way = 2 * Math.PI * random.nextDouble();
            Twist moves = new Twist(speed * Math.cos(way), speed * Math.sin(way), random.nextGaussian());
            WayToBalls.Found found = over(from, moves, 4, Collections.emptyList());
            scenes++;
            if (found == null) {
                none++;
                continue;
            }
            balls += found.many;
            away += pushed(from, found).size();
            assertTrue("scene " + seed + ": it would look for another way at once", ways().isStillGood(found, 0, wanted, unwanted));
            for (int i = 1; i < found.at.size(); i++) assertTrue("scene " + seed + ": in order", found.at.get(i) >= found.at.get(i - 1));
            List<SeenBall> in = taken("scene " + seed, found), swept = pushed(from, found, wanted);
            for (SeenBall b : found.balls) if (!in.contains(b)) missed++;
            for (SeenBall b : unwanted) if (in.contains(b)) wrong++;
            wanted.sort((a, b) -> Double.compare(Math.hypot(a.x - from.x, a.y - from.y), Math.hypot(b.x - from.x, b.y - from.y)));
            intake -= 3; // these surely get in
            in = taken("scene " + seed, found);
            in.removeAll(swept); // these roll away before they get there
            in.removeAll(found.balls);
            in.retainAll(wanted.subList(0, 12)); // it doesn't think about the rest
            others += in.size();
        }
        assertTrue(scenes + " scenes", scenes > 100);
        assertTrue("no way in " + none, none <= 1);
        assertTrue(balls + " balls", balls > 3.9 * (scenes - none));
        assertTrue("missed " + missed, missed <= 2);
        assertTrue("pushed away " + away, away <= 5);
        assertTrue("took " + wrong + " that it must not have", wrong <= 2);
        assertEquals("balls that got in by the way, and it has not counted them", 0, others);
    }

    private void put(Random random, List<SeenBall> all, BallKind kind, boolean alone, Pose robot) {
        for (int tries = 0; tries < 100; tries++) {
            double x = -68 + 136 * random.nextDouble(), y = -68 + 136 * random.nextDouble();
            if (!alone) { // next to the last one
                SeenBall last = all.get(all.size() - 1);
                double way = 2 * Math.PI * random.nextDouble(), away = kind.thick + 4 * random.nextDouble();
                x = last.x + away * Math.cos(way);
                y = last.y + away * Math.sin(way);
            }
            boolean free = Math.max(Math.abs(x), Math.abs(y)) < Game.FIELD_WALL - kind.thick / 2 && Math.hypot(x - robot.x, y - robot.y) > 14;
            for (SeenBall b : wanted) free &= Math.hypot(b.x - x, b.y - y) >= (b.kind.thick + kind.thick) / 2;
            for (SeenBall b : unwanted) free &= Math.hypot(b.x - x, b.y - y) >= (b.kind.thick + kind.thick) / 2;
            for (Obstacle o : FIELD) free &= o.distanceTo(x, y) > kind.thick / 2;
            if (!free) continue;
            all.add(ball(kind, x, y));
            return;
        }
        throw new AssertionError("no room for a ball");
    }

    @Test
    public void knowsWhereItsIntakeIs() {
        Intake front = new Intake(17, 15, 0, 0), left = new Intake(17, 15, 9, 92), behind = new Intake(17, 15, 30, 180);
        assertEquals(5.5, front.half, 0);
        assertEquals(8.5, front.reach, 0);
        assertEquals(7.5, front.side, 0);
        assertEquals(4.5, left.half, 0);
        assertEquals(Math.PI / 2, left.faces, 1e-9);
        assertEquals(7.5, left.reach, 0);
        assertEquals(8.5, left.side, 0);
        assertEquals("no wider than the robot", 7.5, behind.half, 0);
        assertEquals("right below its front edge", 8.5, front.line, 0);
        assertEquals("behind that", 6, new Intake(17, 15, 9, 90, -1.5).line, 0);
        assertEquals("nothing counts on more", 7.5, new Intake(17, 15, 9, 90, 1.5).line, 0);
        assertNotNull(behind);
    }
}
