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

    /**
     * If the camera doesn't sit where the robot believes, the tags that it has seen don't lie to each other as they do on the map. A robot that doesn't know
     * where it is then goes on not knowing it.
     */
    @Test
    public void aLostRobotOnlyBelievesTagsThatFitEachOther() {
        TagMap map = new TagMap().tag(1, 6.5, 70, 15, 12).tag(2, 6.5, 70, -15, 12);
        Pose at = Pose.of(10, -4, 5);
        for (double closer : new double[] {0, 1, 3}) { // so many inches closer to each other than on the map
            estimator.reset(Pose.ZERO, Pose.ZERO, 0);
            estimator.guess();
            for (int i = 1; i <= 100; i++) {
                double time = i * 0.02;
                estimator.odometry(time, Pose.ZERO);
                for (TagMap.Landmark l : map.tags()) {
                    double[] p = l.places.get(0);
                    Pose seen = new Pose(p[0], p[1] - Math.signum(p[1]) * closer / 2, 0).relativeTo(at);
                    estimator.see(new TagSighting(time - 0.020, l, seen.x - 7, seen.y, 3, CAMERA, 600));
                }
            }
            assertEquals(closer + " in closer", closer > 1, estimator.isGuess());
            if (closer <= 1) assertEquals(0, estimator.pose().distanceTo(at), 1);
        }
    }

    // ---- Wrong pictures --------------------------------------------------------------------------

    /** Now and then a single picture shows a tag inches from where it is. Whatever is news only counts once the next picture shows it, too. */
    @Test
    public void newsNeedsASecondPicture() {
        for (double[] by : new double[][] {{6, 0}, {-6, 0}, {0, 4.5}, {0, -4.5}, {4, 3}}) {
            startAtTheMiddle();
            TagSighting right = from(Pose.ZERO, 0);
            estimator.odometry(0.04, Pose.ZERO);
            assertFalse(estimator.see(sighting(0.04, right.ahead + by[0], right.left + by[1], right.up)));
            assertEquals(0, estimator.pose().distanceTo(Pose.ZERO), 0);
            assertEquals(0, estimator.pose().heading, 0);
            estimator.odometry(0.08, Pose.ZERO);
            assertFalse("wrong in another way", estimator.see(sighting(0.08, right.ahead - by[0], right.left - by[1], right.up)));
            assertEquals(0, estimator.pose().distanceTo(Pose.ZERO), 0);
            estimator.odometry(0.12, Pose.ZERO);
            assertTrue("this one is no news", estimator.see(from(Pose.ZERO, 0.12)));

            startAtTheMiddle();
            for (int i = 1; i <= 2; i++) {
                estimator.odometry(0.04 * i, Pose.ZERO);
                assertEquals(i > 1, estimator.see(sighting(0.04 * i, right.ahead + by[0], right.left + by[1], right.up)));
            }
        }
    }

    /** How far away a tag seems is off in the same way for a while, most for one that is far away. So a handful of such pictures says little. */
    @Test
    public void aHandfulOfPicturesOfAFarTagHardlyMovesIt() {
        double time = 0;
        for (int i = 0; i < 1000; i++) { // it drives up and down in front of the tag, and learns what its camera is like
            time += 0.02;
            Pose at = Pose.of(10 - 20 * Math.cos(time), 0, 0);
            estimator.odometry(time, at);
            if (i % 2 == 0) estimator.see(from(at, time - 0.020));
        }
        Pose last = Pose.of(10 - 20 * Math.cos(time), 0, 0), far = Pose.of(-45, 0, 0);
        for (int i = 1; i <= 100; i++) {
            time += 0.02;
            estimator.odometry(time, new Pose(last.x + (far.x - last.x) * i / 100, 0, 0));
        }
        assertEquals(0, estimator.pose().distanceTo(far), 0.5);
        for (int i = 0; i < 10; i++) {
            time += 0.04;
            estimator.odometry(time, far);
            estimator.see(from(Pose.of(-53, 0, 0), time - 0.020));
        }
        assertEquals(0, estimator.recoveries());
        assertEquals(estimator.pose() + "", 0, estimator.pose().distanceTo(far), 2);
    }

    /** From when on did the tags say that the robot is elsewhere, before it has believed them? */
    @Test
    public void knowsSinceWhenTheTagsHaveDisagreed() {
        double time = 0;
        for (int i = 0; i < 50; i++) {
            time += 0.04;
            estimator.odometry(time, Pose.ZERO);
            estimator.see(from(Pose.ZERO, time));
        }
        double moved = time;
        while (estimator.recoveries() == 0 && time < moved + 2) {
            time += 0.04;
            estimator.odometry(time, Pose.ZERO);
            estimator.see(from(Pose.of(0, -25, 0), time));
        }
        assertEquals(1, estimator.recoveries());
        assertEquals(moved + 0.04, estimator.strangeSince(), 1e-9);

        // A robot that is lost has gone by nothing before the moment when they have shown it where it is.
        TagMap map = new TagMap().tag(1, 6.5, 70, 15, 12).tag(2, 6.5, 70, -15, 12);
        estimator.reset(Pose.ZERO, Pose.ZERO, time);
        estimator.guess();
        double lost = time;
        while (estimator.isGuess() && time < lost + 2) {
            time += 0.04;
            estimator.odometry(time, Pose.ZERO);
            lookAround(map, Pose.of(10, -4, 5), time);
        }
        assertTrue("found after " + (time - lost) + " s", time > lost + 0.3 && time < lost + 1);
        assertEquals(time - 0.020, estimator.strangeSince(), 1e-9);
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

    // ---- A camera that somebody has moved --------------------------------------------------------

    private Pose truth = Pose.of(-20, 5, 0), counted = Pose.of(3, 4, 90);
    private double time;

    /** Somebody puts the robot there and says so. */
    private void putDown() {
        estimator.reset(truth, counted, time);
    }

    /** The robot drives this far, and its odometry notices all of it. But its camera says that it is 12 in further to the right. */
    private void goesAstray(double ahead, double left, double turn) {
        for (int i = 0; i < 100; i++) {
            Pose step = new Pose(ahead / 100, left / 100, turn / 100);
            truth = truth.plusLocal(step);
            counted = counted.plusLocal(step);
            time += 0.02;
            estimator.odometry(time, counted);
            estimator.see(from(new Pose(truth.x, truth.y - 12, truth.heading), time));
        }
        assertTrue("it believes the camera", estimator.pose().distanceTo(truth) > 6);
    }

    /** Without what the camera has said, the robot is right where it really is, because its odometry has never been wrong. */
    private void assertKnowsItWithoutTheCamera() {
        estimator.forgetCameras(counted, time);
        assertEquals(estimator.pose() + " instead of " + truth, 0, estimator.pose().distanceTo(truth), 1e-6);
        assertEquals(estimator.pose() + " instead of " + truth, 0, estimator.pose().headingErrorDegrees(truth), 1e-6);
        assertFalse(estimator.isGuess());
        assertNull("it also forgets what it has learned about the camera", estimator.report(CAMERA));
    }

    @Test
    public void withoutTheCameraItIsWhereTheOdometryHasIt() {
        putDown();
        goesAstray(10, 3, 0.1);
        assertKnowsItWithoutTheCamera();
        assertTrue("it isn't as sure as somebody who puts it down", estimator.positionUncertainty() > 1);
        goesAstray(-8, 2, -0.1);
        assertKnowsItWithoutTheCamera();
    }

    /** The tags had it right until somebody moved the camera. So it goes on from where it was then, although its odometry has slipped since it was put down. */
    @Test
    public void goesOnFromWhereItWasLastKnownToBe() {
        putDown();
        goesAstray(10, 3, 0.1);
        truth = truth.plusLocal(new Pose(2, -1, 0.05));
        estimator.trusts(truth, counted, time);
        goesAstray(-8, 2, -0.1);
        assertKnowsItWithoutTheCamera();
    }

    /** The odometry has failed for a moment and begins anew, somewhere else. */
    @Test
    public void thatStaysSoWhenTheOdometryBeginsAnew() {
        putDown();
        goesAstray(10, 3, 0.1);
        Pose moved = new Pose(2, 1, 0.05);
        truth = truth.plusLocal(moved);
        counted = Pose.of(-7, 30, 200);
        estimator.goOn(moved, counted, time);
        goesAstray(-5, 2, 0);
        assertKnowsItWithoutTheCamera();
    }

    /** A wall says more about its own direction than the odometry. */
    @Test
    public void thatStaysSoAfterAWall() {
        putDown();
        goesAstray(10, 3, 0.1);
        truth = new Pose(truth.x - 1.5, truth.y, truth.heading + 0.02); // this is how far the odometry was off
        estimator.liesAgainstWall(true, truth.x, truth.heading, 8);
        goesAstray(-5, 2, 0);
        assertKnowsItWithoutTheCamera();
    }

    /** Its wheels have spun at something, so it has never left its place. */
    @Test
    public void thatStaysSoAfterItsWheelsHaveSpun() {
        for (int putLate = 0; putLate < 3; putLate++) {
            putDown();
            goesAstray(10, 3, 0.1);
            double then = time;
            for (int i = 0; i < 50; i++) {
                if (i == 20 && putLate == 1) estimator.reset(truth, counted, time);
                if (i == 20 && putLate == 2) estimator.trusts(truth, counted, time);
                time += 0.01;
                counted = counted.plusLocal(new Pose(0.2, 0.05, 0));
                estimator.odometry(time, counted);
            }
            estimator.stoodSince(then);
            goesAstray(-5, 2, 0);
            assertKnowsItWithoutTheCamera();
        }
    }

    /** The driver says which way is ahead, or that the robot is further on. That has nothing to do with the camera, so it stays. */
    @Test
    public void whatSomebodyHasSaidStays() {
        putDown();
        goesAstray(10, 3, 0);
        Pose said = estimator.pose().plusLocal(new Pose(4, 1, 0.3));
        estimator.reset(said, counted, time, 12, 0.1);
        truth = truth.plusLocal(new Pose(4, 1, 0.3));
        assertKnowsItWithoutTheCamera();
    }

    /** If nobody but the camera has ever said where the robot is, nobody knows that any more. */
    @Test
    public void withoutAnybodyElseItIsAGuess() {
        putDown();
        estimator.guess();
        for (int i = 0; i < 50; i++) {
            time += 0.02;
            estimator.odometry(time, counted);
            estimator.see(from(truth, time));
        }
        Pose before = estimator.pose();
        estimator.forgetCameras(counted, time);
        assertTrue(estimator.isGuess());
        assertEquals("but nothing better is known", 0, estimator.pose().distanceTo(before), 1e-9);

        // until the robot has found out by itself where its camera sits
        estimator.found(truth, counted, time, 1, 0.02);
        assertFalse(estimator.isGuess());
        goesAstray(5, 0, 0);
        assertKnowsItWithoutTheCamera();
    }

    /** The robot has found out by itself where its camera sits, and says how well. If it isn't sure, tags elsewhere are more likely the camera's fault. */
    @Test
    public void aCameraThatItHasFoundItselfMayBeFurtherOff() {
        double[] moved = new double[2];
        for (int i = 0; i < 2; i++) {
            CameraMount found = CAMERA.within(i == 0 ? 0.3 : 3, i == 0 ? 0.3 : 4);
            estimator = new PoseEstimator();
            estimator.reset(Pose.ZERO, Pose.ZERO, 0, 2, Math.toRadians(2));
            for (int k = 1; k <= 100; k++) {
                estimator.odometry(0.02 * k, Pose.ZERO);
                TagSighting t = from(Pose.of(0, -5, 0), 0.02 * k);
                estimator.see(new TagSighting(t.time, tag, t.ahead, t.left, t.up, found, 600));
            }
            moved[i] = estimator.pose().distanceTo(Pose.ZERO);
        }
        assertTrue(moved[0] + " and " + moved[1] + " in", moved[0] > 0.3 && moved[1] < 0.5 * moved[0]);
    }

    /** What the robot has found out by itself is in no file that somebody could correct, so it says something else if the tags don't fit. */
    @Test
    public void saysThatSomebodyHasMovedACameraThatItHasFoundItself() {
        String moved = "The camera sees tags 6 in from where they should be. Has somebody moved it? The robot finds out by itself where it sits now,"
            + " while it drives around and turns a little with tags in view.";
        CameraMount itself = CAMERA.within(0.5, 0.5);
        assertEquals(moved, off(itself, 6, 0).problem());
        assertEquals(moved, off(itself, 0, -6).problem());
        assertNull(off(itself, 3.5, 3.5).problem());
        assertEquals("The camera sees all tags 6 in too low. Check its height and pitchUp in Robot.java.", off(CAMERA, 0, -6).problem());
    }

    /** What the tags say about a camera that sees them so many inches from where they should be. */
    private static CameraReport off(CameraMount mount, double tooFar, double tooHigh) {
        return new CameraReport(mount, mount.pitchUp(20).yawLeft(20), 1, 1, 1, 1, tooFar, false, false, tooHigh);
    }
}
