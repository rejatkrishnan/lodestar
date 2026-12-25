package io.github.rejatkrishnan.lodestar.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import java.util.Random;
import org.junit.Before;
import org.junit.Test;

/** One tag on a wall, and a camera that looks straight at it. */
public class PoseEstimatorTest {
    private static final CameraMount CAMERA = CameraMount.at(7, 0, 9);

    private final TagMap.Landmark tag = new TagMap().tag(1, 6.5, 70, 0, 12).get(1);
    private PoseEstimator estimator;

    @Before
    public void startAtTheMiddle() {
        estimator = new PoseEstimator();
        estimator.reset(Pose.ZERO, Pose.ZERO, 0);
    }

    private TagSighting sighting(double time, double ahead, double left, double up) {
        return new TagSighting(time, tag, ahead, left, up, CAMERA, 600);
    }

    /** What the camera sees of the tag from here. */
    private TagSighting from(Pose at, double time) {
        double dx = 70 - at.x, dy = -at.y, c = Math.cos(at.heading), s = Math.sin(at.heading);
        return sighting(time, dx * c + dy * s - 7, -dx * s + dy * c, 3);
    }

    @Test
    public void withoutTagsItIsTheOdometry() {
        // The odometry started somewhere else and faced another way.
        estimator.reset(Pose.of(10, 20, 90), Pose.of(3, -4, 30), 0);
        estimator.odometry(1, new Pose(3 + 10 * Math.cos(Math.toRadians(30)), -4 + 10 * Math.sin(Math.toRadians(30)),
                Math.toRadians(75)));
        Pose at = estimator.pose();
        assertEquals(10, at.x, 1e-9);
        assertEquals(30, at.y, 1e-9);
        assertEquals(135, at.headingDegrees(), 1e-9);
        assertNull(estimator.report(CAMERA));
    }

    /** A camera that returns nonsense for a moment must not do any harm. */
    @Test
    public void impossibleSightingsAreIgnored() {
        double[] nonsense = {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY, 1e9, -50, 0};
        double time = 0;
        for (int i = 0; i < 200; i++) {
            time += 0.01;
            estimator.odometry(time, Pose.ZERO);
            double bad = nonsense[i % nonsense.length];
            assertFalse(estimator.see(sighting(time, bad, 0, 3)));
            assertFalse(estimator.see(sighting(time, 63, i % 6 == 4 || i % 6 == 5 ? Double.NaN : bad, 3)));
            assertFalse(estimator.see(sighting(time, 63, 0, i % 6 == 4 || i % 6 == 5 ? Double.NaN : bad)));
            assertEquals(0, estimator.pose().distanceTo(Pose.ZERO), 0);
            if (i % 3 == 0) estimator.see(from(Pose.ZERO, time));
        }
        assertEquals(0, estimator.pose().distanceTo(Pose.ZERO), 0.5);
        assertTrue(estimator.accepted() > 50);
        assertEquals(0, estimator.recoveries());
    }

    /** It remembers where the odometry was for a few seconds. A picture from before that cannot be placed. */
    @Test
    public void aPictureThatIsTooOldIsIgnored() {
        for (int i = 1; i <= 1000; i++) estimator.odometry(i * 0.01, Pose.of(i * 0.03, 0, 0));
        assertFalse(estimator.see(from(Pose.of(6, 0, 0), 2)));
        assertEquals(30, estimator.pose().x, 1e-9);
        assertTrue(estimator.see(from(Pose.of(28.5, 0, 0), 9.5)));
        assertEquals(30, estimator.pose().x, 0.5);
    }

    /** Pictures arrive late. The robot has driven on by then, and must not be put back to where it was. */
    @Test
    public void latePicturesDoNotHoldTheRobotBack() {
        double time = 0, x = 0;
        for (int i = 0; i < 400; i++) {
            time += 0.01;
            x = 30 * Math.sin(time);
            estimator.odometry(time, Pose.of(x, 0, 0));
            double then = time - 0.120;
            if (i % 4 == 0 && then > 0.05) estimator.see(from(Pose.of(30 * Math.sin(then - 0.020), 0, 0), then));
        }
        assertEquals(x, estimator.pose().x, 0.3);
        assertTrue(estimator.accepted() > 80);
    }

    /** Three hours of practice in one go, with a tag on each wall and a gyro that turns away by a third of a degree a minute. */
    @Test
    public void staysExactForHours() {
        TagMap map = new TagMap().tag(1, 6.5, 70, 0, 12).tag(2, 6.5, 0, 70, 12).tag(3, 6.5, -70, 0, 12).tag(4, 6.5, 0, -70, 12);
        Random random = new Random(5);
        double time = 0, wheels = 0;
        Pose at = Pose.ZERO, counted = Pose.ZERO;
        for (int i = 0; i < 360_000; i++) {
            double dt = 0.02 + 0.02 * random.nextDouble();
            time += dt;
            double a = time / 5, turn = a / 3;
            Pose next = new Pose(40 * Math.sin(a), 25 * Math.sin(2 * a), turn), step = next.relativeTo(at);
            wheels += 0.0001 * dt;
            // The odometry adds up its own steps, which are 0.4% too long, along a heading that turns away.
            counted = new Pose(counted.x, counted.y, at.heading + wheels)
                    .plusLocal(new Pose(1.004 * step.x, 1.004 * step.y, step.heading));
            at = next;
            estimator.odometry(time, counted);
            if (i % 4 > 0) continue; // a picture every four loops
            lookAround(map, at, time);
            if (i % 4000 == 0) {
                assertEquals("after " + Math.round(time / 60) + " minutes", 0, estimator.pose().distanceTo(at), 1);
                assertEquals(0, estimator.pose().headingErrorDegrees(at), 1.5);
            }
        }
    }

    /** Shows the filter every tag that is in view of the camera from here. */
    private void lookAround(TagMap map, Pose at, double time) {
        for (TagMap.Landmark l : map.tags()) {
            double[] p = l.places.get(0);
            Pose seen = new Pose(p[0], p[1], 0).relativeTo(at);
            if (seen.x < 17 || Math.abs(seen.y) > 0.5 * (seen.x - 7)) continue;
            estimator.see(new TagSighting(time - 0.020, l, seen.x - 7, seen.y, 3, CAMERA, 600));
        }
    }

    /** Around a single tag the robot could be anywhere. Once it has turned and seen a second one, it knows. */
    @Test
    public void twoTagsShowWhereTheRobotIs() {
        TagMap map = new TagMap().tag(1, 6.5, 70, 0, 12).tag(2, 6.5, 0, 70, 12);
        Pose begins = Pose.of(20, 15, -15), odometryBegins = Pose.of(-3, 8, 160);
        estimator.reset(Pose.ZERO, odometryBegins, 0);
        estimator.guess();
        double time = 0;
        for (int i = 1; i <= 500; i++) {
            time += 0.01;
            double turned = 125 * Math.max(0, Math.min(1, time - 2)); // it turns between the second and the third second
            Pose at = begins.withHeadingDegrees(-15 + turned);
            estimator.odometry(time, odometryBegins.withHeadingDegrees(160 + turned));
            if (i % 4 == 0) lookAround(map, at, time);
            if (i == 200) assertTrue("one tag was enough", estimator.isGuess());
        }
        assertFalse(estimator.isGuess());
        assertEquals(0, estimator.pose().distanceTo(begins), 0.5);
        assertEquals(110, estimator.pose().headingDegrees(), 1);
    }

    /** Now and then a camera sees a tag quite wrong. That must not turn the robot around. */
    @Test
    public void aFewWrongSightingsDoNotSpoilThePlace() {
        TagMap map = new TagMap().tag(1, 6.5, 70, 8, 12).tag(2, 6.5, 70, -8, 12);
        Pose at = Pose.of(10, -4, 5);
        for (int seed = 0; seed < 20; seed++) {
            Random random = new Random(seed);
            estimator.reset(Pose.ZERO, Pose.ZERO, 0);
            estimator.guess();
            for (int i = 1; i <= 150; i++) {
                double time = i * 0.01;
                estimator.odometry(time, Pose.ZERO);
                if (i % 4 > 0) continue;
                for (TagMap.Landmark l : map.tags()) {
                    double[] p = l.places.get(0);
                    Pose seen = new Pose(p[0], p[1], 0).relativeTo(at);
                    double ahead = (seen.x - 7) * (1 + 0.01 * random.nextGaussian());
                    if (random.nextInt(12) == 0) ahead *= 0.6 + 0.8 * random.nextDouble();
                    estimator.see(new TagSighting(time - 0.020, l, ahead, seen.y * ahead / (seen.x - 7), 3, CAMERA, 600));
                }
            }
            assertFalse(estimator.isGuess());
            assertEquals("seed " + seed, 0, estimator.pose().distanceTo(at), 4);
            assertEquals("seed " + seed, 5, estimator.pose().headingDegrees(), 4);
        }
    }

    // ---- How a camera is tilted --------------------------------------------------------------------------

    /** Lets a camera that is tilted by {@code real} degrees more than the code says look at a tag from so many inches away. */
    private static void look(TiltVotes votes, double real, double[] heights, int at, double away, double seconds) {
        double angle = Math.atan2(heights[at] - 9, away) - Math.toRadians(real), range = Math.hypot(heights[at] - 9, away);
        for (double t = 0; t < seconds; t += 0.05) {
            votes.add(heights, 9, range * Math.cos(angle), range * Math.sin(angle), 0, 0.05);
        }
    }

    @Test
    public void aTagWithOneHeightGivesTheTiltAway() {
        TiltVotes votes = new TiltVotes();
        look(votes, -9, new double[] {30}, 0, 50, 0.5);
        assertTrue("too soon to say", Double.isNaN(votes.betterThan(0)));
        look(votes, -9, new double[] {30}, 0, 50, 1);
        assertEquals(-9, Math.toDegrees(votes.betterThan(0)), 0.6);
        assertTrue(Double.isNaN(votes.betterThan(Math.toRadians(-9))));
    }

    /** One that can hang at two heights fits two tilts. Seen from elsewhere as well, only one of them is left. */
    @Test
    public void twoPlacesSettleWhichHeightItWas() {
        double[] heights = {35.5, 49.8};
        TiltVotes votes = new TiltVotes();
        look(votes, 0, heights, 0, 60, 6);
        assertTrue("the code may well be right", Double.isNaN(votes.betterThan(0)));
        votes = new TiltVotes();
        look(votes, 12, heights, 0, 60, 3);
        look(votes, 12, heights, 1, 35, 3);
        assertEquals(12, Math.toDegrees(votes.betterThan(0)), 0.6);
    }

    @Test
    public void afterAKnockTheNewTiltWins() {
        TiltVotes votes = new TiltVotes();
        look(votes, 0, new double[] {30}, 0, 50, 60);
        look(votes, 7, new double[] {30}, 0, 45, 3);
        assertTrue("not yet", Double.isNaN(votes.betterThan(0)));
        look(votes, 7, new double[] {30}, 0, 40, 9);
        assertEquals(7, Math.toDegrees(votes.betterThan(0)), 0.6);
    }

    // ---- Walls -----------------------------------------------------------------------------------

    /** A wall says how far the robot is from it, and which way it faces. Where it is along the wall, it can't say. */
    @Test
    public void aWallTellsOnePartOfThePlace() {
        estimator.reset(Pose.of(60, 10, 3), Pose.ZERO, 0, 1, Math.toRadians(2));
        assertTrue(estimator.liesAgainstWall(true, 62, 0, 8));
        Pose at = estimator.pose();
        assertEquals(62, at.x, 0.15);
        assertEquals(10, at.y, 1e-9);
        assertEquals(0, at.headingDegrees(), 0.15);

        estimator.reset(Pose.of(10, -60, 87), Pose.ZERO, 0, 1, Math.toRadians(2));
        assertTrue(estimator.liesAgainstWall(false, -62, Math.PI / 2, 8));
        at = estimator.pose();
        assertEquals(10, at.x, 1e-9);
        assertEquals(-62, at.y, 0.15);
        assertEquals(90, at.headingDegrees(), 0.15);
    }

    /** It drove 60 in with a heading that was off by 2 degrees. When it finds that out, it also knows where that has taken it. */
    @Test
    public void whatAWallSaysAboutTheHeadingAlsoCorrectsTheWayThere() {
        estimator.reset(Pose.ZERO, Pose.ZERO, 0, 0.1, Math.toRadians(2));
        for (int i = 1; i <= 100; i++) estimator.odometry(0.01 * i, new Pose(0.6 * i, 0, 0));
        assertEquals(0, estimator.pose().y, 1e-9);
        assertTrue(estimator.liesAgainstWall(true, 60 * Math.cos(Math.toRadians(2)), Math.toRadians(2), 8));
        assertEquals(60 * Math.sin(Math.toRadians(2)), estimator.pose().y, 0.2);
        assertEquals(2, estimator.pose().headingDegrees(), 0.1);
    }

    /** A robot that was sure of a wrong place believes the wall. A quarter of the error would be too much to keep. */
    @Test
    public void aRobotThatWasTooSureBelievesTheWall() {
        estimator.reset(Pose.of(60, 10, 0), Pose.ZERO, 0, 0.2, Math.toRadians(0.5));
        assertTrue(estimator.liesAgainstWall(true, 62.5, 0, 8));
        assertEquals(62.5, estimator.pose().x, 0.1);
        // What has pushed it may have pushed it to the side as well.
        assertTrue(estimator.positionUncertainty() > 1);
    }

    /** It is far away from the wall, or turned by as much as a ball at one end of its side would turn it. Or nobody knows where it is. */
    @Test
    public void somethingElseIsNoWall() {
        Pose at = Pose.of(60, 10, 0);
        estimator.reset(at, Pose.ZERO, 0, 0.5, Math.toRadians(1));
        assertFalse(estimator.liesAgainstWall(true, 69, 0, 8));
        assertFalse(estimator.liesAgainstWall(true, 60.5, Math.toRadians(9), 8));
        assertFalse(estimator.mayFace(Math.toRadians(9), Math.toRadians(2)));
        assertTrue(estimator.mayFace(Math.toRadians(3), 0));
        assertEquals(0, estimator.pose().distanceTo(at), 0);
        // Even a robot that has no idea which way it faces is not turned as much by a wall.
        estimator.reset(at, Pose.ZERO, 0, 0.5, 1);
        assertFalse(estimator.mayFace(Math.toRadians(7), 0));

        estimator.guess();
        assertFalse(estimator.liesAgainstWall(true, 60, 0, 8));
    }

    /** Drive wheels spin while a wall holds the robot. That was no way that it drove, also not for a camera picture from that time. */
    @Test
    public void wheelsThatSpinDoNotMoveTheRobot() {
        estimator.reset(Pose.ZERO, Pose.of(3, 4, 90), 0);
        for (int i = 1; i <= 100; i++) estimator.odometry(0.01 * i, Pose.of(3, 4 + 0.1 * i, 90));
        for (int i = 1; i <= 50; i++) estimator.odometry(1 + 0.01 * i, Pose.of(3 - 0.1 * i, 14 + 0.2 * i, 90 + 0.05 * i));
        assertEquals(20, estimator.pose().x, 1e-6);
        assertEquals(5, estimator.pose().y, 1e-6);
        estimator.stoodSince(1);
        assertEquals(10, estimator.pose().x, 0.21);
        assertEquals(0, estimator.pose().y, 0.11);
        assertEquals(2.5, estimator.pose().headingDegrees(), 1e-6); // it may have turned
        for (int i = 0; i < 20; i++) assertTrue(estimator.see(from(Pose.of(10, 0, 0.05 * 2 * i), 1 + 0.02 * i)));
        assertEquals(10, estimator.pose().x, 0.3);
        assertEquals(0, estimator.pose().y, 0.3);

        Pose from = estimator.pose();
        for (int i = 1; i <= 50; i++) estimator.odometry(1.5 + 0.01 * i, Pose.of(-2, 24 + 0.1 * i, 92.5));
        assertEquals(5, estimator.pose().distanceTo(from), 1e-6);
    }
}
