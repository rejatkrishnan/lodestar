package io.github.rejatkrishnan.lodestar.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.season.Game;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import org.junit.Test;

/** What the robot remembers of the balls that its camera sees, and which of them it has. The camera looks to the front, 20 times a second. */
public class SeenBallsTest {
    private static final double EVERY = 0.05, LENGTH = 17, WIDTH = 15, INTAKE = 11;
    private static final FloorScan VIEW = new FloorScan(160, 122, CameraMount.at(7, 0, 9).pitchUp(-10), 160);

    /** From here to the red wall and back, nothing is in the way. */
    private static final Pose START = Pose.of(-55, -45, 0);

    private final SeenBalls memory = new SeenBalls(new Biobuzz().obstacles(14), Game.FIELD_WALL);
    private final List<double[]> balls = new ArrayList<>(); // where they really lie: x, y
    private final List<Traffic.Other> robots = new ArrayList<>();
    private double time;
    private double further; // its camera is tilted a little. So something 80 in away seems to be so many inches further away

    public SeenBallsTest() {
        memory.robotIs(LENGTH, WIDTH, new Intake(LENGTH, WIDTH, INTAKE, 0));
        memory.looksFor(Biobuzz.POLLEN);
    }

    private double[] ball(double x, double y) {
        double[] b = {x, y};
        balls.add(b);
        return b;
    }

    /** The next picture. This robot is here. Beyond 55 in, a camera may miss a ball, but this one sees them all up to 75. */
    private void sees(Pose here) {
        double[] begins = new double[VIEW.width];
        Arrays.fill(begins, Double.POSITIVE_INFINITY);
        BallPicture floor = new BallPicture(time, Collections.<BallSighting>emptyList(), VIEW, begins);
        List<BallSighting> seen = new ArrayList<>();
        for (double[] b : balls) {
            Pose at = new Pose(b[0], b[1], 0).relativeTo(here);
            double away = Math.hypot(at.x - 7, at.y), more = 1 + further * away / (80 * 80);
            boolean isFar = away > 55 && away < 75 && Math.abs(at.y) < 0.4 * at.x;
            if (!isFar && !floor.wouldShow(Biobuzz.POLLEN, at.x, at.y)) continue;
            seen.add(new BallSighting(Biobuzz.POLLEN, 7 + (at.x - 7) * more, at.y * more, away * more));
        }
        memory.see(new BallPicture(time, seen, VIEW, begins), here, 0, robots);
        look(here);
    }

    /** The robot is here. Its camera has no new picture. */
    private void look(Pose here) {
        memory.look(time, here, robots);
        time += EVERY;
    }

    private void sees(Pose here, int pictures) {
        for (int i = 0; i < pictures; i++) sees(here);
    }

    /** Drives straight ahead over so many inches at 30 in/s, or backwards. */
    private Pose drives(Pose from, double inches) {
        double step = Math.copySign(30 * EVERY, inches);
        for (double s = 0; Math.abs(s) < Math.abs(inches); s += step) sees(from.plusLocal(new Pose(s, 0, 0)));
        Pose there = from.plusLocal(new Pose(inches, 0, 0));
        sees(there);
        return there;
    }

    private SeenBall only() {
        assertEquals("balls on the floor", 1, memory.all().size());
        return memory.all().get(0);
    }

    private void knows(int onTheFloor, int inTheRobot) {
        assertEquals("balls on the floor", onTheFloor, memory.all().size());
        assertEquals("balls in the robot", inTheRobot, memory.inside().size());
    }

    @Test
    public void believesTheThirdPicture() {
        ball(-20, -44);
        sees(START, 2);
        knows(0, 0);
        sees(START);
        SeenBall b = only();
        assertEquals(-20, b.x, 0.01);
        assertEquals(-44, b.y, 0.01);
        assertTrue(b.lies());
        // Somebody takes it away.
        balls.clear();
        sees(START, 2);
        assertEquals("one picture may miss it", 1, memory.all().size());
        sees(START);
        knows(0, 0);
    }

    @Test
    public void remembersForAWhileWhatIsBehindIt() {
        ball(-20, -44);
        sees(START, 10);
        Pose away = Pose.of(-55, -45, 180);
        double turned = time;
        while (time < turned + 14) sees(away);
        assertEquals(-20, only().x, 0.1);
        while (time < turned + 16) sees(away);
        knows(0, 0);
    }

    @Test
    public void hasTheBallOnceItsIntakeIsAboveIt() {
        ball(-20, -44);
        Pose there = drives(START, 35 - LENGTH / 2 - 1);
        knows(1, 0);
        drives(there, 2);
        knows(0, 1);
        assertEquals(Biobuzz.POLLEN, memory.inside().all().get(0).kind);
        memory.inside().emptied();
        knows(0, 0);
    }

    /** One intake sits 2 inches further back. Another one reaches out in front of the robot, but nobody knows exactly where the ball lies. */
    @Test
    public void knowsWhereItsIntakeGetsHoldOfABall() {
        for (double reaches : new double[] {-2, 0, 2}) {
            memory.robotIs(LENGTH, WIDTH, new Intake(LENGTH, WIDTH, INTAKE, 0, reaches));
            memory.forget();
            memory.inside().emptied();
            balls.clear();
            ball(-20, -44);
            Pose there = drives(START, 35 - LENGTH / 2 - Math.min(0, reaches) - 0.5);
            knows(1, 0);
            drives(there, 1);
            knows(0, 1);
        }
    }

    /** The ball touches the front of the robot when the driver lets go of the button. The intake still pulls it in. */
    @Test
    public void hasTheBallThatItsIntakeTouchesWhenItStops() {
        for (boolean touches : new boolean[] {true, false}) {
            balls.clear();
            memory.inside().emptied();
            memory.forget();
            memory.takes(true, false);
            ball(-20, -44);
            Pose there = drives(START, 35 - LENGTH / 2 - (touches ? 1.8 : 3));
            knows(1, 0);
            memory.takes(false, false);
            look(there);
            knows(touches ? 0 : 1, touches ? 1 : 0);
            if (!touches) continue;
            // If it still lies there, the camera shows that once the robot has backed away.
            drives(there, -20);
            knows(1, 0);
        }
    }

    /** The launcher takes the ball that came in first, and the intake gives back the one that came in last. */
    @Test
    public void knowsWhichOfThemHaveLeftIt() {
        for (int i = 0; i < 4; i++) ball(-22 + 7 * i, -45);
        drives(START, 60);
        knows(0, 4);
        List<SeenBall> had = memory.inside().all();
        memory.inside().launched(1);
        assertEquals(had.subList(1, 4), memory.inside().all());
        memory.inside().spatOut(1);
        assertEquals(had.subList(1, 3), memory.inside().all());
        memory.inside().launched(0);
        knows(0, 2);
        memory.inside().launched(5);
        knows(0, 0);
        memory.inside().spatOut(1);
        knows(0, 0);
    }

    /** With its intake off, it only pushes them, so it has none of them. */
    @Test
    public void countsNoneWhileItsIntakeIsOff() {
        ball(-20, -44);
        memory.takes(false, false);
        drives(START, 35);
        knows(0, 0);
    }

    /** A ball that its frame touches beside the intake rolls somewhere. Nobody knows where until the camera sees it again. */
    @Test
    public void doesNotKnowWhereAPushedBallIs() {
        double[] ball = ball(-20, -45 + INTAKE / 2 + 1);
        Pose there = drives(START, 35 - LENGTH / 2 - 3);
        knows(1, 0);
        ball[0] = 60; // out of its sight
        there = drives(there, 4);
        knows(0, 0);
        ball[0] = there.x + 32;
        sees(there, 3);
        assertEquals(there.x + 32, only().x, 0.01);
        knows(1, 0);
    }

    /** One rolls out in front of it, where a moment ago there was none. That must be the one that it had. */
    /** The driver has let go of the button right in front of balls at a wall, so the robot only pushes against them. */
    @Test
    public void aBallBetweenTheRobotAndAWallCanNotGetAway() {
        double at = Game.FIELD_WALL - Biobuzz.POLLEN.thick / 2, front = LENGTH / 2 + 0.8, side = WIDTH / 2 + 0.8;
        double[][] stuck = {{0, front, 0}, {180, front, 0}, {180, front, 6}, {0, front, -7}, {90, side, 0}, {-90, side, 5}, {15, front + 0.2, 0}};
        double[][] corner = {{45, 11.8, 0}, {30, 11.6, 2.2}}, along = {{90, 6.8, -front}, {-90, 6.8, -front}, {0, 8.3, -side}, {180, 8.3, -side}};
        for (int wall = 0; wall < 4; wall++) {
            for (double[] it : stuck) assertEquals(Arrays.toString(it) + " at wall " + wall, 1, pushed(at, it, wall, false));
            for (double[] it : corner) assertEquals(Arrays.toString(it) + " at wall " + wall, 0, pushed(at, it, wall, false));
            for (double[] it : along) assertEquals(Arrays.toString(it) + " along wall " + wall, 0, pushed(at, it, wall, true));
        }
        assertEquals("the wall is too far away", 0, pushed(at - 3, stuck[0], 0, false));
    }

    /**
     * How many balls the robot still knows after it has touched one with its intake off.
     *
     * @param at how far the ball is from the middle of the field
     * @param robot its heading if the wall is ahead, how far its middle is from the ball, and how far to the left of the ball it is, as one looks at the wall
     * @param along it comes along the wall, and not straight to it
     */
    private int pushed(double at, double[] robot, int wall, boolean along) {
        balls.clear();
        memory.forget();
        memory.takes(false, false);
        Pose turn = Pose.of(0, 0, 90 * wall), b = turn.plusLocal(new Pose(at, 45, 0));
        ball(b.x, b.y);
        sees(turn.plusLocal(new Pose(at - 40, 45, 0)), 5);
        only();
        for (double left = 8; left >= 0; left -= 0.5) {
            look(turn.plusLocal(Pose.of(at - robot[1] - (along ? 0 : left), 45 + robot[2] - (along ? left : 0), robot[0])));
        }
        return memory.all().size();
    }

    @Test
    public void oneThatComesOutAgainIsNotInIt() {
        double[] ball = ball(-20, -44);
        Pose there = drives(START, 35 - LENGTH / 2 + 1);
        knows(0, 1);
        balls.clear();
        sees(there, 5);
        ball[0] = there.x + 32;
        balls.add(ball);
        sees(there, 3);
        knows(1, 0);
    }

    /**
     * Three lie in a row, one behind the other. Two that hide each other look like one, so the camera misses the third one, and once also the second
     * one. When the third one shows up, it isn't the one that the robot has just got.
     */
    @Test
    public void oneThatShowsUpBehindOthersIsAnotherOne() {
        ball(-20, -45);
        double[] second = ball(-6, -45);
        sees(START, 5);
        balls.remove(second);
        sees(START, 2);
        balls.add(second);
        Pose there = drives(START, 35 - LENGTH / 2 + 1);
        knows(1, 1);
        ball(-0.5, -45);
        sees(there, 3);
        knows(2, 1);
    }

    /** One that it has only seen now, because it comes into view, is another one. So is one that turns up much later. */
    @Test
    public void anotherOneIsNotTheOneThatItHas() {
        ball(-20, -44);
        ball(30, -44); // from the start too far away to be seen
        Pose there = drives(START, 35 - LENGTH / 2 + 1);
        balls.remove(0);
        sees(there, 5);
        there = drives(there, 10);
        knows(1, 1);
        double began = time;
        while (time < began + 4) sees(there);
        ball(there.x + 32, -50);
        sees(there, 3);
        knows(2, 1);
    }

    /** A yellow sticker on the floor. Its camera always sees it, and the robot gets nothing there. */
    @Test
    public void givesUpWhatIsNoBall() {
        ball(-20, -44);
        double onIt = 35 - LENGTH / 2 + 1;
        drives(START, onIt);
        knows(0, 1);
        Pose back = drives(START.plusLocal(new Pose(onIt, 0, 0)), -onIt);
        knows(1, 0); // so it thinks that the ball got out again
        drives(back, onIt);
        double second = time;
        while (time < second + 14) sees(START);
        assertTrue("it still drives there: " + memory.all(), memory.all().isEmpty());
        while (time < second + 17) sees(START);
        assertEquals("by now there may be a real one", 1, memory.all().size());
    }

    /** It rolls away at 25 in/s, and the floor slows it down. */
    @Test
    public void knowsWhereABallStops() {
        double[] ball = ball(-30, -45);
        double speed = 25, way = 0;
        while (speed > 12) {
            sees(START);
            way += EVERY * (speed - 7.5 * EVERY);
            ball[0] = -30 + way;
            speed -= 15 * EVERY;
        }
        SeenBall b = only();
        assertFalse("it rolls", b.lies());
        assertEquals("in/s", speed, b.vx, 5);
        assertEquals("it stops at", -30 + 25 * 25 / 30.0, b.stopsAtX(), 3.5);
        assertEquals(-45, b.stopsAtY(), 0.5);
        // Then the robot turns away. Nobody knows for long where such a ball is.
        double turned = time;
        while (time < turned + 4) sees(Pose.of(-55, -45, 180));
        knows(0, 0);
    }

    /** One that rolls, as x, y, vx and vy: the floor slows it down, and it bounces off the red wall. */
    private double[] rolling(double x, double y, double vx, double vy) {
        double[] b = {x, y, vx, vy};
        balls.add(b);
        return b;
    }

    private static void rolls(double[] b) {
        double step = 0.001, most = Game.FIELD_WALL - Biobuzz.POLLEN.thick / 2;
        for (int i = 0; i < Math.round(EVERY / step); i++) {
            double left = Math.max(0, 1 - 15 * step / Math.max(1e-9, Math.hypot(b[2], b[3])));
            b[2] *= left;
            b[3] *= left;
            b[0] += b[2] * step;
            b[1] += b[3] * step;
            if (b[1] < -most && b[3] < 0) b[3] *= -0.4;
        }
    }

    /** It rolls against the wall and off that again, while the robot looks somewhere else. */
    @Test
    public void knowsWhereABallGoesThatItDoesNotSee() {
        double[] ball = rolling(-34, -50, 5, -38);
        Pose here = Pose.of(-30, -20, 270), away = Pose.of(-30, -20, 90);
        while (ball[1] > -60) {
            sees(here);
            rolls(ball);
        }
        SeenBall b = only();
        assertFalse(b.lies());
        double began = time, comes = b.comesIn(time), endX = b.stopsAtX(), endY = b.stopsAtY();
        boolean atWall = false;
        while (Math.hypot(ball[2], ball[3]) > 0) {
            sees(away);
            rolls(ball);
            atWall |= ball[3] > 0;
            assertEquals("after " + (time - began) + " s", 0, Math.hypot(b.x - ball[0], b.y - ball[1]), 4);
        }
        assertTrue("it has bounced off the wall, and now it is at " + ball[1], atWall && ball[1] > -66);
        assertEquals("it has known that before", 0, Math.hypot(endX - ball[0], endY - ball[1]), 4);
        assertEquals("and when", time - began - 0.5, comes, 0.35);
        assertEquals("now it is there", 0, b.comesIn(time), 0.35);
        // It is the same one when the robot looks there again.
        sees(here, 10);
        assertEquals(b, only());
        assertTrue(b.lies());
        assertEquals(0, Math.hypot(b.x - ball[0], b.y - ball[1]), 0.5);
    }

    /** It rolls to the robot, which stands there. The robot has it when it comes, and not as soon as it knows where the ball will stop. */
    @Test
    public void hasARollingBallOnceItComes() {
        double[] ball = rolling(-10, -45, -45, 0);
        double front = START.x + LENGTH / 2;
        while (ball[0] > front - 3) {
            sees(START);
            rolls(ball);
            if (ball[0] > front + 2.5) assertEquals("the ball is at " + ball[0], 0, memory.inside().size());
        }
        knows(0, 1);
    }

    /** The camera can't see the floor right in front of the intake. So the robot has it once it should be there. */
    @Test
    public void alsoHasOneThatItLostSightOf() {
        double[] ball = rolling(-10, -45, -35, 0);
        double front = START.x + LENGTH / 2;
        while (ball[2] < 0) {
            if (ball[0] > -24) sees(START);
            else look(START);
            rolls(ball);
            if (ball[0] > front + 3) assertEquals("the ball is at " + ball[0], 0, memory.inside().size());
        }
        assertTrue("it ends in the intake, at " + ball[0], ball[0] < front - 0.5);
        knows(0, 1);
    }

    /** From far away, a ball seems to be somewhere else, because the camera is tilted a little. The robot has seen it from nearby before that. */
    @Test
    public void aLookFromFarAwayDoesNotMoveIt() {
        further = 8;
        ball(-20, -44);
        Pose near = Pose.of(-52, -45, 0), far = Pose.of(55, -45, 180);
        sees(near, 10);
        double x = only().x;
        assertEquals(-20, x, 1);
        for (double then = time + 4; time < then; ) look(far);
        sees(far, 20);
        assertEquals(x, only().x, 0.1);
        assertTrue(only().lies());
    }

    /** From far away, nobody can tell exactly where it is. Once the robot is near, that is still the same one, and not a second one. */
    @Test
    public void isTheSameOneFromNearby() {
        further = 8;
        ball(-20, -44);
        Pose far = Pose.of(55, -45, 180), near = Pose.of(10, -45, 180);
        sees(far, 5);
        assertTrue("it seems to be at " + only().x, only().x < -25);
        for (double then = time + 1; time < then; ) look(near);
        for (int i = 0; i < 10; i++) {
            sees(near);
            only();
        }
        assertEquals(-20, only().x, 1);
        assertTrue(only().lies());
    }

    /** The first few pictures from far away show it much too near. The next ones are right, although the robot backs away meanwhile. */
    @Test
    public void believesAllPicturesFromFarAway() {
        ball(15, -45);
        further = -8;
        sees(START, 4);
        assertTrue("it seems to be at " + only().x, only().x < 11);
        further = 0;
        for (int i = 1; i <= 15; i++) {
            sees(START.plusLocal(new Pose(-0.05 * i, 0, 0)));
            only(); // no second one
        }
        assertEquals(15, only().x, 0.5);
    }

    /** However many pictures there are from far away, all of them are off by nearly the same, so they are not much better than one. */
    @Test
    public void manyLooksFromFarAwayAreNoBetterThanAFew() {
        further = 16; // somebody has bumped into the camera
        ball(-20, -44);
        sees(Pose.of(55, -45, 180), 60);
        double x = only().x;
        assertTrue("it seems to be at " + x, x < -31);
        for (int i = 0; i < 12; i++) {
            sees(Pose.of(10, -45, 180));
            only(); // it is that ball, and not a second one
        }
        assertEquals(-20, only().x, 2);
    }

    /** The robot stops in front of balls at a wall. It only has those that it nearly touches. */
    @Test
    public void hasABallAtTheWallIfItGetsThatClose() {
        double y = -Game.FIELD_WALL + Biobuzz.POLLEN.thick / 2, touches = y + (Biobuzz.POLLEN.thick + LENGTH) / 2;
        ball(-20, y);
        Pose there = drives(Pose.of(-20, -30, 270), -30 - touches - 2);
        memory.stoodBefore(only(), time, there);
        knows(1, 0);
        there = drives(there, 1.6);
        memory.stoodBefore(only(), time, there);
        knows(0, 1);
    }

    /** With long flaps, it has the ball although it stands 2 inches in front of it. */
    @Test
    public void hasItSoonerWithLongFlaps() {
        memory.robotIs(LENGTH, WIDTH, new Intake(LENGTH, WIDTH, INTAKE, 0, 3));
        double y = -Game.FIELD_WALL + Biobuzz.POLLEN.thick / 2, touches = y + (Biobuzz.POLLEN.thick + LENGTH) / 2;
        ball(-20, y);
        Pose there = drives(Pose.of(-20, -30, 270), -30 - touches - 2);
        knows(1, 0);
        memory.stoodBefore(only(), time, there);
        knows(0, 1);
    }

    /** It never gets close enough to this one, so it doesn't try that again and again. */
    @Test
    public void givesUpABallThatItCanNotReach() {
        ball(-20, -69);
        Pose from = Pose.of(-20, -30, 270);
        for (int i = 0; i < 2; i++) {
            Pose there = drives(from, 27);
            memory.stoodBefore(only(), time, there);
            knows(1, 0);
            drives(there, -27);
        }
        sees(from, 5);
        knows(0, 0);
    }

    /** What looks like a ball at another robot is a part of it, or it has that ball. */
    @Test
    public void leavesOthersTheirBalls() {
        ball(-20, -44);
        ball(0, -44);
        sees(START, 5);
        knows(2, 0);
        Traffic.Other o = new Traffic.Other();
        o.starts(-20, -36, 1);
        o.times = 3;
        robots.add(o);
        sees(START, 5);
        assertEquals(0, only().x, 0.1);
    }

    /** Outside of the field and in the FLOWERs, there are balls, too. */
    @Test
    public void leavesBallsThatItCanNotGet() {
        Pose here = Pose.of(16, -35, 270);
        ball(23.4, -68);
        sees(here, 5);
        knows(0, 0);
        ball(8, -Game.FIELD_WALL - 5);
        sees(here, 5);
        knows(0, 0);
        // Pictures are never exact. So one that seems to be half in the wall lies at the wall.
        ball(8, -Game.FIELD_WALL);
        sees(here, 5);
        assertEquals(-Game.FIELD_WALL + 1.4, only().y, 0.01);
    }

    /** Once an AprilTag tells the robot that it is somewhere else, all the balls are, too. */
    @Test
    public void startsAgainWhenItWasLost() {
        ball(-20, -44);
        ball(15, -44);
        drives(START, 35 - LENGTH / 2 + 1);
        knows(1, 1);
        memory.forget();
        knows(0, 1);
    }
}
