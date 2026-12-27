package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import io.github.rejatkrishnan.lodestar.control.PathFollower;
import io.github.rejatkrishnan.lodestar.control.Tuning;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.path.PathBuilder;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Random;
import org.junit.Test;

/** Whatever path a team writes, the robot drives it to its end. */
public class AnyPathTest {
    private SimHardware hardware;
    private TestRobot robot;
    private Pose furthest; // where the robot got the furthest from the start
    private double furthestTurn, seconds;

    private void place(Pose at, int seed) {
        hardware = new SimHardware(new SimConfig(), seed);
        hardware.saveCalibration(TestRobot.tunedOnce());
        hardware.place(at);
        robot = new TestRobot(false, false);
        robot.connect(hardware);
        robot.drive.setPose(at);
    }

    /** Drives a path to its end, and returns how far the robot really was from the path at most. */
    private double drive(Path path) {
        robot.run(robot.drive.follow(path));
        PathFollower follower = robot.drive.follower();
        double began = hardware.sim.seconds(), worst = 0;
        furthest = path.start();
        furthestTurn = path.start().heading;
        do {
            robot.loop();
            hardware.advance(0.012);
            Pose at = hardware.sim.truePose();
            double near = follower.distanceAlongPath(), off = Double.MAX_VALUE;
            for (double s = near - 3; s <= near + 3; s += 0.1) {
                off = Math.min(off, at.distanceTo(path.poseAt(Math.max(0, Math.min(1, s / path.length())))));
            }
            worst = Math.max(worst, off);
            if (at.distanceTo(path.start()) > furthest.distanceTo(path.start())) furthest = at;
            furthestTurn += Math.max(0, Math.IEEEremainder(at.heading - furthestTurn, 2 * Math.PI));
            assertTrue("took too long: " + path, hardware.sim.seconds() - began < 40);
        } while (!follower.isDone());
        seconds = hardware.sim.seconds() - began;
        assertFalse("gave up", follower.gaveUp());
        assertEquals(0, hardware.sim.truePose().distanceTo(path.end()), 1);
        assertEquals(0, hardware.sim.truePose().headingErrorDegrees(path.end()), 2);
        return worst;
    }

    @Test
    public void drivesInAndStraightBackOut() {
        place(Pose.of(0, 0, 90), 3);
        boolean[] there = {false};
        Path path = Path.from(0, 0, 90).lineTo(0, 30).doAt(1, () -> there[0] = robot.pose().y > 29.5).lineTo(0, 4).build();
        assertEquals(2, path.legs().size());
        assertEquals(56, path.length(), 1e-6);
        assertTrue(drive(path) < 0.5);
        assertEquals(30, furthest.y, 0.4);
        assertTrue("the action belongs to the turning point", there[0]);
    }

    /** A program of the team's own may work out a way, point by point. */
    @Test
    public void drivesAlongAnyPoints() {
        int n = 91;
        double[] x = new double[n], y = new double[n], headings = new double[n];
        for (int i = 0; i < n; i++) { // most of a circle, and the robot turns the other way meanwhile
            double turned = Math.toRadians(3 * i);
            x[i] = 25 * Math.cos(turned) - 25;
            y[i] = 25 * Math.sin(turned);
            headings[i] = Math.PI - turned / 2;
        }
        Path path = Path.along(x, y, headings);
        assertEquals(25 * 1.5 * Math.PI, path.length(), 0.02);
        for (double share = 0; share <= 1; share += 0.01) {
            Pose at = path.poseAt(share);
            assertEquals(25, Math.hypot(at.x + 25, at.y), 0.005);
            assertEquals(0, Pose.of(0, 0, 180 - 135 * share).headingErrorDegrees(at), 0.05);
        }
        place(path.start(), 3);
        assertTrue(drive(path) < 0.5);
        for (double[][] wrong : new double[][][] {{{0, 1}, {0, 1}, {0, 0}}, {{0, 1, 2}, {0, 1}, {0, 0, 0}}, {{5, 5, 5}, {1, 1, 1}, {0, 1, 2}},
                {{0, Double.NaN, 2}, {0, 0, 0}, {0, 0, 0}}}) {
            try {
                Path.along(wrong[0], wrong[1], wrong[2]);
                fail("a way that nobody can drive");
            } catch (IllegalArgumentException e) {
                assertTrue(e.getMessage(), e.getMessage().contains("Path.along(...)"));
            }
        }
    }

    /** Two paths in a row are one, with everything that happens on the way, and the robot turns on the spot in between. */
    @Test
    public void drivesTwoPathsAsOne() {
        List<String> done = new ArrayList<>();
        Path first = Path.from(0, 0, 0).lineTo(20, 0).doAt(0.5, () -> done.add("first at " + 5 * Math.round(robot.pose().x / 5))).build();
        Path second = Path.from(20, 0, 90).lineTo(20, 30).doAt(0.5, () -> done.add("second at " + 5 * Math.round(robot.pose().y / 5))).build();
        Path both = first.then(second);
        assertEquals(50, both.length(), 1e-6);
        assertEquals(2, both.legs().size());
        place(both.start(), 3);
        assertTrue(drive(both) < 0.5);
        assertEquals(Arrays.asList("first at 10", "second at 15"), done);
    }

    /** A wall stops the robot 1.5 inches before the place where it was to turn back. */
    @Test
    public void turnsBackAtAWallThatIsInTheWay() {
        place(Pose.of(40, 0, 0), 3);
        hardware.sim.walls(70.5, 18, 18);
        Path path = Path.from(40, 0, 0).lineTo(63, 0).lineTo(40, 0).build();
        drive(path);
        assertEquals(61.5, furthest.x, 0.3);
        assertTrue("waited at the wall", seconds < 3.5);
    }

    /** A robot that pushes against a wall shakes. It must notice that it gets nowhere, also when it was told to go to a spot. */
    @Test
    public void doesNotPushAgainstAWallForLong() {
        for (int i = 0; i < 2; i++) {
            place(Pose.of(40, 0, 0), 3);
            hardware.sim.walls(70.5, 18, 18);
            robot.run(i == 0 ? robot.drive.follow(Path.from(40, 0, 0).lineTo(66, 0).build()) : robot.drive.goTo(66, 0, 0));
            double began = hardware.sim.seconds(), there = Double.NaN;
            do {
                robot.loop();
                hardware.advance(0.012);
                if (Double.isNaN(there) && hardware.sim.truePose().x > 61.4) there = hardware.sim.seconds();
                assertTrue("took too long", hardware.sim.seconds() - began < 5);
            } while (!robot.drive.follower().isDone());
            assertTrue(robot.drive.follower().gaveUp());
            assertTrue("pushed for " + (hardware.sim.seconds() - there), hardware.sim.seconds() - there < 1.3);
            assertTrue("took the wall for a slippery floor", robot.drive.follower().floorGrip() > 0.9);
        }
    }

    @Test
    public void facesTheNewWayBeforeItDrivesBack() {
        place(Pose.of(0, 0, 0), 3);
        Path path = Path.from(0, 0, 0).faceForward().lineTo(30, 0).lineTo(5, 3).build();
        assertEquals(0, path.legs().get(0).end().headingDegrees(), 1e-6);
        assertEquals(173.2, path.legs().get(1).start().headingDegrees(), 0.1);
        assertTrue(drive(path) < 0.6);
        // From the stop to the next stop the front points where the robot drives.
        for (double f = 0.6; f < 1; f += 0.1) assertEquals(173.2, path.poseAt(f).headingDegrees(), 0.1);
    }

    /** The smooth curve through these points turns back within half an inch. No robot can drive that without a stop. */
    @Test
    public void stopsInAHairpin() {
        Vec2[][] tight = {
            {Vec2.of(46.4, -5), Vec2.of(32.3, 25.5)}, {Vec2.of(26.6, -53.4), Vec2.of(-44.2, 43.4)},
        };
        Pose[] from = {Pose.of(34.7, 33.3, 90), Pose.of(-37.9, 36.1, 0)};
        for (int i = 0; i < tight.length; i++) {
            Path path = Path.from(from[i]).through(tight[i]).turnTo(180).build();
            assertEquals(2, path.legs().size());
            place(from[i], 3);
            assertTrue(drive(path) < 1);
        }
        // A bend that is only a little wider is driven in one go.
        assertEquals(1, Path.from(0, 0, 0).through(Vec2.of(20, 0), Vec2.of(20, 12), Vec2.of(0, 12)).build().legs().size());
    }

    /** Where a curve ends in a hook, the robot would swing around on a few inches, only to stop and drive back. It leaves the hook out. */
    @Test
    public void cutsOffAHookAtAStop() {
        Path path = Path.from(0, 0, 90).curveTo(11.1, 20.5, 8.7, 16.9).lineTo(-20.2, -21.9).build();
        assertEquals(2, path.legs().size());
        place(path.start(), 19);
        double off = drive(path);
        assertTrue("strayed " + off, off < 0.5);
        assertTrue("took " + seconds, seconds < 2.5);
    }

    /** After a drive that was cut short, the next path begins somewhere else. */
    @Test
    public void beginsFromSomewhereElse() {
        Path hardlyMoves = Path.from(0, 0, -90).lineTo(0, 1.5).turnTo(0).build(), goesFar = Path.from(0, 0, 0).lineTo(40, 0).build();
        for (Pose from : new Pose[] {Pose.of(0, -20, 90), Pose.of(15, -10, 90), Pose.of(-20, 5, 0)}) {
            place(from, 3);
            drive(hardlyMoves);
            assertTrue("took " + seconds + " from " + from, seconds < 2.3);
            place(from, 3);
            drive(goesFar);
            assertTrue("took " + seconds + " from " + from, seconds < 2.6);
        }
    }

    /** The robot stands an inch behind a path that is hardly longer than that. */
    @Test
    public void beginsAnInchBehindAShortPath() {
        double[][] to = {{0.2, -0.2, 270}, {0, -0.5, 270}, {-0.3, 0, 0}, {-0.3, -0.3, 270}};
        double[][] from = {{-0.71, 0.71}, {0, 1}, {1.1, 0}, {0.71, 0.71}};
        int[] days = {3, 1, 9, 2};
        for (int i = 0; i < 4; i++) {
            place(Pose.of(from[i][0], from[i][1], 90), days[i]);
            drive(Path.from(0, 0, 90).lineTo(to[i][0], to[i][1]).turnTo(to[i][2]).build());
            assertTrue("took " + seconds, seconds < 1.6);
        }
    }

    /** When the start lies straight ahead, there is no reason to slow down for it. */
    @Test
    public void drivesThroughAStartThatLiesAhead() {
        place(Pose.of(0, -20, 90), 3);
        drive(Path.from(0, 0, 90).lineTo(0, 30).build());
        double through = seconds;
        place(Pose.of(0, -20, 90), 3);
        drive(Path.from(0, -20, 90).lineTo(0, 30).build());
        assertEquals(seconds, through, 0.03);
    }

    @Test
    public void turnsALotOnAnInch() {
        for (double inches : new double[] {1, 2, 4}) {
            for (int way = 10; way < 360; way += 45) {
                place(Pose.of(0, 0, 0), way);
                double x = inches * Math.cos(Math.toRadians(way)), y = inches * Math.sin(Math.toRadians(way));
                assertTrue(drive(Path.from(0, 0, 0).lineTo(x, y, 135).build()) < 0.4);
                assertTrue("turned to " + Math.toDegrees(furthestTurn), Math.toDegrees(furthestTurn) < 155);
            }
        }
    }

    /** The robot goes on facing exactly the way a piece says, also when hardly anything of that piece is straight. */
    @Test
    public void keepsTheHeadingItTurnedTo() {
        place(Pose.of(0, 0, 0), 3);
        Path path = Path.from(0, 0, 0).lineTo(20, 0).lineTo(20, 6).turnTo(90).lineTo(-10, 6).build();
        assertEquals(1, path.legs().size());
        assertEquals(90, path.poseAt(0.75).headingDegrees(), 1e-6);
        assertEquals(90, path.end().headingDegrees(), 1e-6);
        assertTrue(drive(path) < 0.5);
        assertEquals(26.565, Path.from(0, 0, 0).lineTo(20, 0).lineTo(24, 2).faceForward().lineTo(50, 0).keepHeading()
                .build().end().headingDegrees(), 1e-3);
        // Some of these have a hairpin, where the robot stops in the middle of its turn.
        Random r = new Random(1);
        for (int i = 0; i < 2000; i++) {
            PathBuilder random = Path.from(0, 0, 15 * r.nextInt(24));
            int asked = 15 * r.nextInt(24) - 180, pieces = 1 + r.nextInt(4), turn = r.nextInt(pieces);
            for (int k = 0; k < pieces; k++) {
                double far = r.nextBoolean() ? 6 : 50, x = between(r, -far, far), y = between(r, -far, far);
                if (r.nextBoolean()) random.lineTo(x, y);
                else random.curveTo(between(r, -far, far), between(r, -far, far), x, y);
                if (k == turn) random.turnTo(asked);
            }
            assertEquals(0, random.build().end().headingErrorDegrees(Pose.of(0, 0, asked)), 1e-6);
        }
    }

    /** What stands behind a move to where the robot already is must not change the move before it. */
    @Test
    public void aMoveToTheSamePlaceChangesNothing() {
        Path path = Path.from(0, 0, 0).lineTo(30, 0).turnTo(90).lineTo(30, 0).keepHeading().maxSpeed(10).lineTo(30, 30).build();
        assertEquals(60, path.length(), 9);
        assertEquals(90, path.end().headingDegrees(), 1e-6);
        place(path.start(), 3);
        drive(path);
        assertTrue("took " + seconds, seconds > 3.5 && seconds < 5); // 30 in at 10 in/s, and the first 30 in fast
    }

    /** Corners, curves, hairpins, short moves and turns in any order. */
    @Test
    public void drivesAnyPathToItsEnd() {
        double forecasts = 0;
        int paths = 0;
        for (int seed = 0; seed < 60; seed++) {
            Path path = random(new Random(seed));
            place(path.start(), seed);
            double off = drive(path);
            assertTrue("path " + seed + " strayed " + off, off < 1);
            double before = 0;
            for (double[] leg : PathFollower.forecast(path, robot.calibration().model, robot.tuning(), 12.5)) {
                for (double time : leg) {
                    assertTrue(time >= before);
                    before = time;
                }
            }
            assertEquals("path " + seed, seconds, before, 0.2 + 0.1 * seconds);
            forecasts += before / seconds;
            paths++;
        }
        assertEquals(1, forecasts / paths, 0.03);
    }

    /** It comes into the bend fast, but the battery has no volts for driving and turning at that speed. So it gets slower there. */
    @Test
    public void foreseesHowLongABendTakes() {
        for (double heading : new double[] {90, 180, -90}) {
            Path path = Path.from(-55, -45, 0).lineTo(-15, -45).curveTo(25, -45, 25, 0).turnTo(heading).build();
            double took = 0;
            for (int day = 1; day <= 3; day++) {
                hardware = new SimHardware(new SimConfig(), day);
                hardware.saveCalibration(TestRobot.tunedOnce());
                took += TestRobot.secondsFor(path, new TestRobot(false, false), hardware) / 3;
            }
            double[] times = PathFollower.forecast(path, TestRobot.tunedOnce().model, new Tuning(), 12.5)[0];
            assertEquals("turning to " + heading, took, times[times.length - 1], 0.08);
        }
    }

    private static double between(Random r, double low, double high) {
        return low + (high - low) * r.nextDouble();
    }

    private static Path random(Random r) {
        double x = between(r, -50, 50), y = between(r, -50, 50);
        return somewhere(r, Path.from(x, y, 45 * r.nextInt(8)).cornerRadius(4 * r.nextInt(3)), x, y).build();
    }

    /** Adds 1 to 5 random pieces to a path that is at a place so far. */
    static PathBuilder somewhere(Random r, PathBuilder path, double x, double y) {
        double fromX = 0, fromY = 0;
        for (int k = 1 + r.nextInt(5); k > 0; k--) {
            double toX = between(r, -55, 55), toY = between(r, -55, 55);
            Vec2 bend = Vec2.of(between(r, -55, 55), between(r, -55, 55));
            switch (r.nextInt(6)) {
                case 0: // back the way it came
                    double part = between(r, 0.2, 0.9);
                    toX = x + (fromX - x) * part;
                    toY = y + (fromY - y) * part;
                    path.lineTo(toX, toY);
                    break;
                case 1: // a short one
                    toX = x + between(r, -6, 6);
                    toY = y + between(r, -6, 6);
                    path.lineTo(toX, toY);
                    break;
                case 2:
                    path.curveTo(bend.x, bend.y, toX, toY);
                    break;
                case 3:
                    path.through(bend, Vec2.of(toX, toY));
                    break;
                default:
                    path.lineTo(toX, toY);
            }
            fromX = x;
            fromY = y;
            x = toX;
            y = toY;
            switch (r.nextInt(8)) {
                case 0:
                case 1:
                    path.turnTo(45 * r.nextInt(8));
                    break;
                case 2:
                    path.faceForward();
                    break;
                case 3:
                    path.faceBackward();
                    break;
                case 4:
                    path.facePoint(0, 0);
                    break;
                case 5:
                    path.keepHeading();
                    break;
                default: // as before
            }
        }
        return path;
    }
}
