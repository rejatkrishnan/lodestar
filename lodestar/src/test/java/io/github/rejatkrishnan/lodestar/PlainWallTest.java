package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.PlainRobot.Kind;
import io.github.rejatkrishnan.lodestar.PlainRobot.Sees;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.path.Path;
import org.junit.Test;

/**
 * Robots with plain wheels at a wall. They can't go to the side, so a corner that touches the wall holds them, or turns them. They still
 * have to get on, and must never push against the wall for long.
 */
public class PlainWallTest {
    /** The walls, and where the middle of the robot is when it stands at one with its side or with its front. */
    private static final double WALL = 70.5, SIDE = WALL - PlainRobot.WIDTH / 2, FRONT = WALL - PlainRobot.LENGTH / 2;
    private static final Pose START = Pose.of(48, -48, 90);

    /** Four rubber wheels rub so much in a bend that such a robot can't feel a wall. */
    private static final Kind[] KINDS = {Kind.FOUR_MOTORS, Kind.STARTER, Kind.BELTS, Kind.FRONT_DRIVE};

    private static PlainTrial begin(Kind kind, Sees sees, Pose start, boolean large) {
        PlainTrial it = new PlainTrial(kind, sees, start, large, 1);
        it.hardware.sim.walls(WALL, PlainRobot.LENGTH, PlainRobot.WIDTH);
        return it;
    }

    /** The most power that any of its motors gets within the next second. */
    private static double strongest(PlainTrial it) {
        double[] most = {0};
        it.eachLoop(() -> {
            for (double power : it.robot.drive.lastPowers()) most[0] = Math.max(most[0], Math.abs(power));
        });
        it.loop(1);
        it.eachLoop(() -> {});
        return most[0];
    }

    /** A path that is up to 2 inches too close to a wall. The robot slides along it, and gets to the end. */
    @Test
    public void slidesAlongAWall() {
        for (Kind kind : KINDS) {
            double free = 0;
            for (double inside : new double[] {-4, 0.5, 1, 2}) {
                double x = SIDE + inside;
                Path path = Path.from(START).lineTo(58, -40).lineTo(x, -30).lineTo(x, 20).lineTo(48, 34).build();
                PlainTrial it = begin(kind, Sees.PINPOINT, START, false);
                double seconds = it.arrives(it.robot.drive.follow(path), 12);
                it.assertAt(path.end(), 0.8, 2);
                assertEquals("it doesn't take the wall for a slippery floor", 1, it.follower().floorGrip(), 0);
                if (inside < 0) free = seconds;
                assertTrue(inside + " in too close: " + seconds + " s, without the wall " + free + " s, " + it.state(), seconds < 1.8 * free);
            }
        }
    }

    /** Paths that lead into a wall, in all ways. The robot ends at the wall, turned as its path ends, and says that it got no further. */
    @Test
    public void endsAtAWall() {
        Path nose = Path.from(START).lineTo(68, -48).build();
        Path bend = Path.from(START).curveTo(48, -20, 66, -10).turnTo(0).build();
        Path rear = Path.from(START).curveTo(30, -48, 20, -66).turnTo(180).build();
        Path atAnAngle = Path.from(START).curveTo(new Vec2(FRONT + 2, -10), new Vec2(48, -20)).build();
        Path along = Path.from(START).curveTo(new Vec2(SIDE + 1, 0), new Vec2(48, -24), new Vec2(SIDE + 1, -24)).build();
        for (Kind kind : KINDS) {
            for (Path path : new Path[] {nose, bend, rear, atAnAngle, along}) {
                PlainTrial it = begin(kind, Sees.PINPOINT, START, false);
                double seconds = it.run(it.robot.drive.follow(path), 12), planned = it.follower().expectedSeconds();
                assertTrue("planned " + planned + " s, took " + seconds + " s, " + it.state(), seconds < planned + 2);
                it.loop(1);
                double pushes = strongest(it);
                assertTrue("pushes with " + pushes + ", " + it.state(), pushes < 0.4);
                assertTrue(it.turned(path.end()) + " degrees off, " + it.state(), it.turned(path.end()) < 4);
            }
        }
    }

    /** A place that is inside a wall. The robot leans on the wall a little, and gets there as soon as nothing is in its way any more. */
    @Test
    public void leansOnAWallOnlyALittle() {
        for (Kind kind : KINDS) {
            for (double inside : new double[] {0.3, 1, 2, 5}) {
                Pose place = Pose.of(FRONT + inside, 20, 0);
                PlainTrial it = begin(kind, Sees.PINPOINT, Pose.of(40, 20, 0), false);
                it.run(it.robot.drive.goTo(place), 3);
                assertEquals(it.state(), inside > 0.5, it.follower().gaveUp());
                it.loop(1.5);
                double pushes = strongest(it);
                assertTrue("pushes with " + pushes + ", " + it.state(), pushes < 0.4);
                it.hardware.sim.walls(WALL + 10, PlainRobot.LENGTH, PlainRobot.WIDTH);
                it.loop(1.5);
                it.assertAt(place, 0.5, 2);
            }
        }
    }

    /** Wheels that creep at a wall look as if the robot still got on. */
    @Test
    public void stopsAtAWallWithNothingButDriveEncoders() {
        Path path = Path.from(START).lineTo(68, -48).build();
        for (Kind kind : KINDS) {
            PlainTrial it = begin(kind, Sees.ENCODERS, START, false);
            double seconds = it.run(it.robot.drive.follow(path), 4);
            assertTrue(seconds + " s, " + it.state(), it.follower().gaveUp());
        }
    }

    /** Its corners need more room than its sides, so it has to make some before it turns. */
    @Test
    public void turnsBesideAWall() {
        Pose[] places = {Pose.of(-20, FRONT, 90), Pose.of(SIDE, -FRONT, 90), Pose.of(SIDE, 30, 90), Pose.of(-SIDE, -FRONT, -90)};
        for (Kind kind : KINDS) {
            for (Pose place : places) {
                for (double turn : new double[] {45, -90, 135, 180}) {
                    PlainTrial it = begin(kind, Sees.PINPOINT, place, true);
                    double heading = place.headingDegrees() + turn;
                    it.arrives(it.robot.drive.turnTo(heading), 6);
                    assertTrue(turn + " degrees from " + place + ": " + it.state(), it.turned(Pose.of(0, 0, heading)) < 2);
                    assertEquals(it.state(), 1, it.follower().floorGrip(), 0);
                    assertFalse(it.state(), it.hardware.truePose().distanceTo(place) > 16);
                }
            }
        }
    }
}
