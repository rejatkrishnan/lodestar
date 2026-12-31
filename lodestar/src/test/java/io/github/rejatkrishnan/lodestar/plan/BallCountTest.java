package io.github.rejatkrishnan.lodestar.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import java.util.Arrays;
import java.util.Collections;
import org.junit.Test;

/** How many balls are in the robot, going by a camera, by a sensor that each ball passes, and by sensors at the places where the balls lie. */
public class BallCountTest {
    /** A sensor that sees what the test puts in front of it. */
    private static final class Eye implements Traffic.BallSensor {
        boolean sees;
        int asked; // so often, because balls may come in
        String wrong; // what the drivers read after its name

        @Override
        public boolean sees(boolean soon) {
            if (soon) asked++;
            return sees;
        }

        @Override
        public void seems(String wrong) {
            this.wrong = wrong;
        }
    }

    private double now = 10;
    private boolean runs = true, turnsBack;
    private final BallCount count = new BallCount(this::ball);

    private SeenBall ball() {
        SeenBall b = new SeenBall(Biobuzz.POLLEN, now, 70.67);
        b.gotIn = now;
        return b;
    }

    /** @param place 0 if each ball passes it, or else the number of the ball that covers it */
    private Eye eye(int place) {
        Eye its = new Eye();
        count.add(its, place);
        return its;
    }

    private void goOn(double seconds) {
        for (double end = now + seconds - 1e-9; now < end; ) {
            now += 0.010;
            count.look(now, runs, turnsBack);
        }
    }

    /** One passes the sensor. */
    private void passes(Eye beam) {
        beam.sees = true;
        goOn(0.08);
        beam.sees = false;
        goOn(0.10);
    }

    /** The camera says that one gets in. */
    private SeenBall camera() {
        SeenBall its = ball();
        count.gotIn(its);
        return its;
    }

    private void has(int balls, int surely) {
        assertEquals("balls in the robot", balls, count.size());
        assertEquals("for sure", surely, count.surely());
    }

    @Test
    public void withoutASensorTheCameraCounts() {
        goOn(1);
        SeenBall first = camera(), second = camera();
        goOn(2);
        has(2, -1);
        assertTrue(count.contains(first) && count.mayBeOut().contains(second));
        count.isOut(second);
        has(1, -1);
        assertFalse(count.waits());
    }

    /** Two of three get in without the camera noticing, and one that it has seen rolls away. */
    @Test
    public void aSensorThatEachBallPassesCountsThemAll() {
        Eye beam = eye(0);
        goOn(1);
        has(0, -1);
        SeenBall seen = camera();
        has(1, -1);
        goOn(0.05);
        passes(beam);
        has(1, 1);
        assertTrue("it is the one that the camera has seen", count.contains(seen));
        passes(beam);
        passes(beam);
        has(3, 3);
        camera();
        goOn(2);
        has(3, 3);
    }

    /** Before a sensor has seen its first ball, nobody knows whether it is plugged in. If it is, it knows better which ones have got in. */
    @Test
    public void theCameraCountsUntilTheSensorHasSeenOne() {
        Eye beam = eye(0);
        goOn(1);
        camera();
        goOn(1.1);
        SeenBall second = camera();
        goOn(0.05);
        has(2, -1);
        passes(beam);
        has(1, 1);
        assertTrue("the first one has slipped away", count.contains(second));
    }

    /**
     * What has passed the sensor is in the robot, so if a camera sees a ball at its old place, that is another one. Those that are still on their way
     * may turn out to be on the floor.
     */
    @Test
    public void onlyThoseOnTheirWayMayBeOutAgain() {
        Eye beam = eye(0);
        goOn(1);
        SeenBall first = camera(), second = camera();
        assertEquals(Arrays.asList(first, second), count.mayBeOut());
        goOn(0.05);
        passes(beam);
        has(1, 1);
        assertEquals(Collections.singletonList(second), count.mayBeOut());
        count.isOut(second);
        assertTrue(count.contains(first) && !count.contains(second));
        goOn(2);
        has(1, 1);
    }

    /** The sensor has come loose, but nobody knows that yet. Balls that the camera has counted before a launch are gone after it. */
    @Test
    public void whatHasBeenLaunchedNeverComesBack() {
        Eye beam = eye(0);
        goOn(1);
        passes(beam);
        camera();
        goOn(1.1);
        camera();
        goOn(0.5);
        count.emptied();
        goOn(1.1);
        camera();
        goOn(1.1);
        has(0, 0);
        camera();
        goOn(1.1);
        has(2, -1);
    }

    /** Without a camera, only launches show that something hangs in front of the sensor: the robot has no balls then, and it still sees one. */
    @Test
    public void aSensorMayHangWithoutACamera() {
        Eye beam = eye(0);
        goOn(1);
        beam.sees = true;
        goOn(1);
        has(1, 1);
        count.emptied();
        goOn(6);
        has(0, 0);
        assertNull(beam.wrong);
        count.emptied();
        goOn(0.1);
        has(0, -1);
        assertTrue(beam.wrong, beam.wrong.contains("sees something all the time"));
        beam.sees = false;
        goOn(0.1);
        assertNull(beam.wrong);
        passes(beam);
        has(1, 1);
    }

    /** In some robots, the first balls don't pass the place of the fourth one. That is no reason for a warning, and later the sensor counts again. */
    @Test
    public void theFirstOnesMayTakeAnotherWay() {
        Eye fourth = eye(4);
        goOn(1);
        for (int round = 0; round < 3; round++) {
            count.emptied();
            for (int i = 1; i <= 3; i++) {
                camera();
                goOn(1.1);
                has(i, -1);
            }
        }
        assertNull("it has never had four", fourth.wrong);
        fourth.sees = true;
        goOn(0.6);
        has(4, 4);
    }

    /** The cable of that sensor is loose. The camera has counted four balls, so it must have seen one. */
    @Test
    public void aSensorAtTheFourthPlaceMayAlsoSeeNothing() {
        Eye fourth = eye(4);
        goOn(1);
        for (int i = 1; i <= 6; i++) {
            assertNull(i + " balls", fourth.wrong);
            camera();
            goOn(1.1);
            has(i, -1);
        }
        assertTrue(fourth.wrong, fourth.wrong.contains("has not seen the last balls"));
        fourth.sees = true;
        goOn(0.1);
        assertNull(fourth.wrong);
        fourth.sees = false;
        goOn(2);
        for (int round = 0; round < 3; round++) {
            count.emptied();
            for (int i = 1; i <= 3; i++) {
                camera();
                goOn(1.1);
            }
        }
        assertNull("since then it has never had four", fourth.wrong);
        camera();
        goOn(1.1);
        assertNotNull("this is the fourth one", fourth.wrong);
    }

    /** Somebody pulls at its cable in the middle of a match. Then those that have just got in count, too. */
    @Test
    public void aSensorMayFailLater() {
        Eye beam = eye(0);
        goOn(1);
        passes(beam);
        for (int i = 0; i < 5; i++) {
            has(1, 1);
            camera();
            goOn(0.4);
        }
        has(6, -1);
        goOn(2);
        has(6, -1);
        passes(beam);
        has(7, 7);
    }

    /** The intake turns around while a ball is right in front of the sensor. That one has been counted on its way in, but it gets out again. */
    @Test
    public void aBallMayTurnAroundInFrontOfTheSensor() {
        Eye beam = eye(0);
        goOn(1);
        passes(beam);
        beam.sees = true;
        goOn(0.05);
        has(2, 2);
        runs = false;
        goOn(0.1);
        turnsBack = true;
        goOn(0.05);
        has(2, 2);
        for (int hole = 0; hole < 2; hole++) {
            beam.sees = false;
            goOn(0.01);
            has(1, 1);
            beam.sees = true;
            goOn(0.02);
        }
        beam.sees = false;
        goOn(0.1);
        has(1, 1);
        // The next one has come along. It is counted on its way out, and gets in again.
        beam.sees = true;
        goOn(0.05);
        has(0, 0);
        turnsBack = false;
        runs = true;
        goOn(0.05);
        beam.sees = false;
        goOn(0.05);
        has(1, 1);
        goOn(1);
        has(1, 1);
    }

    /** A robot with room for five, and a sensor at the fifth place. */
    @Test
    public void knowsAtOnceThatTheFifthOneIsGone() {
        Eye fifth = eye(5);
        goOn(1);
        for (int i = 0; i < 5; i++) camera();
        fifth.sees = true;
        goOn(0.3);
        has(5, 5);
        runs = false;
        turnsBack = true;
        fifth.sees = false;
        goOn(0.2);
        has(4, -1);
    }

    /** The balls have holes, and the beam shines through them for a moment. */
    @Test
    public void aBallWithHolesIsStillOne() {
        Eye beam = eye(0);
        goOn(1);
        for (int i = 0; i < 4; i++) {
            beam.sees = true;
            goOn(0.02);
            beam.sees = false;
            goOn(0.01);
        }
        goOn(0.2);
        has(1, 1);
        passes(beam);
        has(2, 2);
    }

    /** It waits until a ball has passed the sensor for good, but not for one that got stuck there. */
    @Test
    public void knowsThatABallIsJustComingIn() {
        Eye beam = eye(0);
        goOn(1);
        assertFalse(count.waits());
        beam.sees = true;
        goOn(0.02);
        has(1, 1);
        assertTrue("it is right in front of the sensor", count.waits());
        beam.sees = false;
        goOn(0.01);
        assertFalse(count.waits());
        beam.sees = true;
        goOn(1.2);
        assertFalse("it has got stuck", count.waits());
    }

    /** The cable of that sensor is loose. After three balls that only the camera has seen, the camera counts again, and knows about all three. */
    @Test
    public void aSensorThatNeverSeesAnythingDoesNotCount() {
        Eye beam = eye(0);
        goOn(1);
        for (int i = 1; i <= 3; i++) {
            camera();
            has(i, -1);
            goOn(1.1);
            has(i, -1);
        }
        camera();
        has(4, -1);
        passes(beam);
        has(4, 4);
        passes(beam);
        has(5, 5);
    }

    /** Once more balls have got in like that, the drivers hear about it, until the sensor sees one again. */
    @Test
    public void tellsThatASensorSeesNothing() {
        Eye beam = eye(0);
        goOn(1);
        for (int i = 1; i <= 7; i++) {
            assertNull(i + " balls", beam.wrong);
            camera();
            goOn(1.1);
            if (i == 6) break;
        }
        assertTrue(beam.wrong, beam.wrong.contains("has not seen the last balls") && beam.wrong.contains("Check its cable"));
        passes(beam);
        assertNull(beam.wrong);
        has(7, 7);
    }

    /** A hit has moved the sensor, or a ball hangs in front of it. So it doesn't see those that come after that, and the camera counts them. */
    @Test
    public void aSensorThatAlwaysSeesSomethingDoesNotCount() {
        Eye beam = eye(0);
        goOn(1);
        beam.sees = true;
        goOn(3);
        has(1, 1);
        for (int i = 0; i < 3; i++) {
            assertEquals(1, count.surely());
            camera();
            goOn(1.1);
        }
        has(4, -1);
        assertNull(beam.wrong);
        for (int i = 0; i < 3; i++) {
            camera();
            goOn(1.1);
        }
        assertTrue(beam.wrong, beam.wrong.contains("sees something all the time"));
        beam.sees = false;
        goOn(0.1);
        assertEquals("nobody knows yet whether it works again", -1, count.surely());
        passes(beam);
        assertNull(beam.wrong);
        has(8, 8);
    }

    /** The same with a sensor at the fourth place. Otherwise the robot would think forever that it is full, and drive to the HIVE without a ball. */
    @Test
    public void aSensorAtOnePlaceMayAlsoSeeSomethingAllTheTime() {
        Eye fourth = eye(4);
        fourth.sees = true;
        goOn(2);
        has(4, 4);
        count.emptied();
        goOn(1);
        count.emptied();
        goOn(1);
        has(4, 4);
        assertNull("one launch is no proof, because a ball may be left in the robot", fourth.wrong);
        goOn(5);
        count.emptied();
        goOn(1);
        has(0, -1);
        assertTrue(fourth.wrong, fourth.wrong.contains("sees something all the time"));
        camera();
        has(1, -1);
        fourth.sees = false;
        goOn(0.1);
        assertNull(fourth.wrong);
        fourth.sees = true;
        goOn(1);
        has(4, 4);
    }

    /** That one works: the fourth ball is always gone after a launch, and later there is another one. */
    @Test
    public void aSensorAtTheFourthPlaceStaysTrusted() {
        Eye fourth = eye(4);
        for (int i = 0; i < 5; i++) {
            fourth.sees = true;
            goOn(3);
            has(4, 4);
            fourth.sees = false;
            goOn(3);
            count.emptied();
            has(0, -1);
            assertNull(fourth.wrong);
        }
    }

    /** Now and then a ball slips away that the camera has counted. That is no reason to stop believing the sensor. */
    @Test
    public void aSensorThatSeesBallsStaysTrusted() {
        Eye beam = eye(0);
        goOn(1);
        for (int i = 1; i <= 6; i++) {
            camera();
            goOn(1.1);
            camera();
            goOn(0.05);
            passes(beam);
            has(i, i);
        }
    }

    /** The intake turns around. The last ones get out, and the camera sees them in front of the robot. */
    @Test
    public void countsBallsOnTheirWayOut() {
        Eye beam = eye(0);
        goOn(1);
        for (int i = 0; i < 4; i++) passes(beam);
        has(4, 4);
        runs = false;
        turnsBack = true;
        goOn(0.1);
        passes(beam);
        has(3, 3);
        count.spatOut(1);
        has(3, 3);
        turnsBack = false;
        assertTrue("the camera sees that one again", count.isKnownToBeOut());
        assertFalse("but no other", count.isKnownToBeOut());
    }

    /** The intake has turned around, and stands still by now. So what comes then gets in, and what has just left its place hasn't come back. */
    @Test
    public void nothingMovesOnceTheIntakeHasStopped() {
        Eye beam = eye(0);
        goOn(1);
        for (int i = 0; i < 3; i++) passes(beam);
        runs = false;
        turnsBack = true;
        goOn(0.2);
        beam.sees = true;
        goOn(0.02);
        has(2, 2);
        turnsBack = false;
        goOn(0.3);
        beam.sees = false; // it falls out
        goOn(0.1);
        has(2, 2);
        passes(beam); // somebody pushes one in
        has(3, 3);
    }

    /** The intake needs a moment to turn around. So what comes, or goes on, right after that still gets in. */
    @Test
    public void theIntakeDoesNotTurnAroundAtOnce() {
        Eye beam = eye(0);
        goOn(1);
        for (int i = 0; i < 4; i++) passes(beam);
        runs = false;
        turnsBack = true;
        goOn(0.02);
        beam.sees = true;
        goOn(0.01);
        has(5, 5);
        goOn(0.1);
        beam.sees = false;
        goOn(0.05);
        has(4, 4); // and then it got out
        turnsBack = false;
        runs = true;
        goOn(0.3);
        beam.sees = true;
        goOn(0.06);
        runs = false;
        turnsBack = true;
        goOn(0.02);
        beam.sees = false;
        goOn(0.05);
        has(5, 5);
        beam.sees = true; // that one comes back
        goOn(0.01);
        has(4, 4);
    }

    /** The last ball leaves its place in front of the sensor while the intake turns backward. It would be too late to wait whether it stays away. */
    @Test
    public void noticesAtOnceThatTheLastOneLeavesItsPlace() {
        for (boolean backward : new boolean[] {true, false}) {
            BallCount its = new BallCount(this::ball);
            Eye fourth = new Eye();
            its.add(fourth, 4);
            fourth.sees = true;
            for (int i = 0; i < 100; i++) its.look(now += 0.010, true, false);
            assertEquals(4, its.surely());
            for (int i = 0; i < 30; i++) its.look(now += 0.010, false, backward);
            fourth.sees = false;
            its.look(now += 0.010, false, backward);
            assertEquals(backward ? 3 : 4, its.size());
        }
    }

    @Test
    public void withoutASensorSomebodySaysHowManyGotOut() {
        goOn(1);
        for (int i = 0; i < 3; i++) camera();
        count.spatOut(2);
        has(1, -1);
        goOn(0.5);
        assertTrue(count.isKnownToBeOut());
        goOn(3);
        assertFalse("that is too long ago", count.isKnownToBeOut());
        count.spatOut(5);
        has(0, -1);
    }

    /** The fourth ball stays in front of the sensor. The first three only pass it. */
    @Test
    public void aSensorAtTheFourthPlaceTellsThatTheRobotIsFull() {
        Eye fourth = eye(4);
        goOn(1);
        has(0, -1);
        for (int i = 0; i < 3; i++) {
            camera();
            goOn(0.1);
            passes(fourth);
            has(i + 1, -1);
        }
        camera();
        assertTrue("the last one is on its way", count.waits());
        goOn(0.1);
        fourth.sees = true;
        goOn(0.20);
        has(4, 4);
        assertFalse(count.waits());
    }

    /** The camera has overlooked two of them. The further the sensor is away from what it has counted, the longer that takes. */
    @Test
    public void aSensorAtTheFourthPlaceKnowsBetterThanTheCamera() {
        Eye fourth = eye(4);
        goOn(1);
        camera();
        camera();
        goOn(0.5);
        fourth.sees = true;
        goOn(0.20);
        has(2, -1);
        goOn(0.10);
        has(4, 4);
        fourth.sees = false;
        goOn(0.5);
        has(4, -1);
        goOn(1);
        has(3, -1);
    }

    /** The camera has counted a fourth one that has slipped away. No ball arrives at that place, so the robot has three. */
    @Test
    public void whatNeverArrivesIsNotInTheRobot() {
        Eye fourth = eye(4);
        goOn(1);
        for (int i = 0; i < 3; i++) {
            camera();
            goOn(0.1);
            passes(fourth);
        }
        camera();
        goOn(0.3);
        has(4, -1);
        assertTrue(count.waits());
        goOn(1);
        has(3, -1);
        assertFalse(count.waits());
    }

    /** One sensor at each place knows the number at any time. */
    @Test
    public void sensorsAtAllPlacesCountExactly() {
        Eye[] eyes = {eye(1), eye(2), eye(3), eye(4)};
        for (int n : new int[] {0, 1, 2, 3, 4, 2, 0, 3}) {
            for (int i = 0; i < 4; i++) eyes[i].sees = i < n;
            goOn(1.5);
            has(n, n);
        }
    }

    /** One place is empty because a ball hangs further back. */
    @Test
    public void aGapBetweenTheBallsCountsAsNone() {
        Eye[] eyes = {eye(1), eye(2), eye(3), eye(4)};
        eyes[0].sees = eyes[1].sees = eyes[3].sees = true;
        goOn(1.5);
        has(3, 3);
    }

    /** Two sensors look at the same place. If they don't agree, there may be a ball. */
    @Test
    public void twoSensorsAtOnePlace() {
        Eye one = eye(4);
        eye(4);
        one.sees = true;
        goOn(1.5);
        has(4, 4);
    }

    /** Somebody has put four balls into the robot before the match. They never passed the sensor. */
    @Test
    public void somebodyMayKnowHowManyThereAre() {
        Eye beam = eye(0);
        goOn(1);
        count.has(4);
        has(4, -1);
        count.launched(3);
        has(1, -1);
        passes(beam);
        has(2, 2);
        count.has(1);
        has(1, 1);
        count.emptied();
        has(0, 0);
    }

    @Test
    public void theSensorsKnowItBetterThanSomebody() {
        Eye fourth = eye(4);
        fourth.sees = true;
        goOn(1.5);
        has(4, 4);
        count.has(2);
        has(4, 4);
    }

    /** Asking some sensors takes time, so nobody asks them while no ball can move. */
    @Test
    public void asksOnlyWhileBallsMayMove() {
        Eye beam = eye(0);
        runs = false;
        goOn(1);
        assertEquals(0, beam.asked);
        runs = true;
        goOn(0.5);
        assertEquals(50, beam.asked, 1);
        runs = false;
        goOn(5);
        assertEquals("until a ball that has just come in has settled", 200, beam.asked, 2);
    }
}
