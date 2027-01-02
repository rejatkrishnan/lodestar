package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.PlainRobot.Kind;
import io.github.rejatkrishnan.lodestar.PlainRobot.Sees;
import io.github.rejatkrishnan.lodestar.control.PathFollower;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.path.PathBuilder;
import java.util.Random;
import org.junit.Test;

/** A robot with plain wheels drives the same paths as one with mecanum wheels. It only faces the way it goes. */
public class PlainPathTest {
    private static final Path S = Path.from(-50, -20, 0).curveTo(0, -20, 0, 0).curveTo(0, 20, 50, 20).build();
    private static final Path CORNER = Path.from(-50, -50, 90).lineTo(-50, 10).turnTo(0).lineTo(10, 10).lineTo(30, 40).turnTo(180).build();
    private static final Path BACK = Path.from(40, 0, 0).curveTo(0, 0, -10, -40).turnTo(90).build();

    /** Drives a path, and says how far its middle was beside that on average. */
    private static double drives(PlainTrial it, Path path, double most) {
        double[] sum = new double[2];
        it.eachLoop(() -> {
            if (it.follower().isTurningOnTheSpot() || it.follower().isDone()) return; // its middle swings around then
            sum[0] += it.beside(path);
            sum[1]++;
        });
        it.arrives(it.robot.drive.follow(path), most);
        it.eachLoop(() -> {});
        return sum[0] / sum[1];
    }

    @Test
    public void followsPaths() {
        for (Kind kind : Kind.values()) {
            for (Path path : new Path[] {S, CORNER, BACK}) {
                PlainTrial it = new PlainTrial(kind, Sees.PINPOINT, path.start(), false, 1);
                double[][] all = PathFollower.forecast(path, it.robot.drive.model(), it.robot.tuning(), 12.5);
                double expects = all[all.length - 1][all[all.length - 1].length - 1];
                double began = it.now(), beside = drives(it, path, 12), seconds = it.now() - began;
                String what = kind + ": " + beside + " in beside " + path + ", " + seconds + " s, expected " + expects;
                // In a corner it turns around its wheels, so afterwards its middle only comes back onto the path bit by bit.
                if (path == S) assertTrue(what, beside < 0.3);
                it.assertAt(path.end(), kind == Kind.RUBBER ? 1 : 0.6, 1.5);
                assertEquals(what, expects, seconds, 0.16 * expects);
                assertEquals("it is the usual floor", 1, it.follower().floorGrip(), 0);
            }
        }
    }

    @Test
    public void followsPathsWithOtherOdometry() {
        for (Sees sees : new Sees[] {Sees.THREE_WHEELS, Sees.OTOS, Sees.ENCODERS}) {
            for (Kind kind : new Kind[] {Kind.STARTER, Kind.FOUR_MOTORS}) {
                for (Path path : new Path[] {S, CORNER}) {
                    PlainTrial it = new PlainTrial(kind, sees, path.start(), false, 2);
                    double began = it.now(), beside = drives(it, path, 12), seconds = it.now() - began;
                    if (path == S) assertTrue(kind + " with " + sees + ": " + beside + " in beside its path", beside < 0.5);
                    // Nobody tells an encoder that its wheel has slipped.
                    it.assertAt(path.end(), sees == Sees.ENCODERS ? 2.5 : 0.8, 1.7);
                    assertTrue(kind + " with " + sees + ": " + seconds + " s", seconds < 7);
                }
            }
        }
    }

    /** Somebody has put it down beside its path, or has pushed it there. */
    @Test
    public void getsOntoItsPath() {
        for (Kind kind : new Kind[] {Kind.FOUR_MOTORS, Kind.STARTER, Kind.FRONT_DRIVE}) {
            for (int looks : new int[] {0, 90, 180}) {
                for (Vec2 from : new Vec2[] {Vec2.of(0, 4), Vec2.of(0, -12), Vec2.of(0, 25), Vec2.of(-10, -5), Vec2.of(15, 8)}) {
                    Pose start = new Pose(S.start().x + from.x, S.start().y + from.y, Math.toRadians(looks));
                    PlainTrial it = new PlainTrial(kind, Sees.PINPOINT, start, false, 3);
                    // From the start of the path, it takes 3.1 to 4 s.
                    it.arrives(it.robot.drive.follow(S), kind == Kind.FOUR_MOTORS ? 4.7 : 6.5);
                    it.assertAt(S.end(), 1.1, 1.6);
                }
            }
        }
    }

    /** With an old battery or a busy hub, its motors react later than when it was tuned. */
    @Test
    public void learnsThatItsMotorsReactLater() {
        for (Kind kind : new Kind[] {Kind.FOUR_MOTORS, Kind.STARTER, Kind.FRONT_DRIVE}) {
            for (double later : new double[] {0, 0.02, 0.04}) {
                PlainTrial it = new PlainTrial(kind, Sees.PINPOINT, CORNER.start(), false, 4, c -> c.commandDelay += later);
                double before = it.follower().reactionTime(), first = it.arrives(it.robot.drive.follow(CORNER), 7);
                double learned = it.follower().reactionTime() - before;
                String what = kind + ", " + later + " s later: believes in " + learned + " after " + first + " s";
                if (later == 0) assertEquals(what, 0, learned, 0.01);
                else assertTrue(what, learned > 0.3 * later && learned < later);
                it.assertAt(CORNER.end(), 1, 1.5);
                Path back = Path.from(CORNER.end()).lineTo(-20, 0).build();
                it.arrives(it.robot.drive.follow(back), 7);
                it.assertAt(back.end(), 1, 1.5);
            }
        }
    }

    @Test
    public void turnsOnTheSpot() {
        for (Kind kind : Kind.values()) {
            for (double floor : new double[] {1, 0.35}) {
                for (int turn : new int[] {90, -90, 180, 20, 5}) {
                    Pose start = Pose.of(-45, 30, 30);
                    PlainTrial it = new PlainTrial(kind, Sees.PINPOINT, start, false, 5, c -> c.grip *= floor);
                    Vec2 from = it.axle(start);
                    double seconds = it.arrives(it.robot.drive.turnTo(30 + turn), floor == 1 ? 1.9 : 2.7), believes = it.follower().floorGrip();
                    Vec2 to = it.axle(it.hardware.truePose());
                    double off = it.turned(Pose.of(0, 0, 30 + turn)), moved = Math.hypot(to.x - from.x, to.y - from.y);
                    String what = kind + " by " + turn + " degrees on a floor with " + floor + " of the grip: " + off + " degrees off, moved by "
                            + moved + " in, " + seconds + " s, believes in " + believes;
                    assertTrue(what, off < (floor == 1 ? 1.5 : 2.3));
                    if (floor == 1) assertEquals(what, 1, believes, 0);
                    else if (Math.abs(turn) >= 20 && kind != Kind.RUBBER) assertTrue(what, believes < 0.65);
                    // On ice it turns around its weight, and nobody can change that. What four rubber wheels turn around, nobody knows exactly.
                    assertTrue(what, moved < (floor < 1 ? 12 : kind == Kind.RUBBER ? 4.5 : 1.2));
                }
            }
        }
    }

    @Test
    public void goesStraightToPlaces() {
        for (Kind kind : Kind.values()) {
            for (Pose goal : new Pose[] {Pose.of(40, 0, 0), Pose.of(-30, 0, 0), Pose.of(0, 30, 0), Pose.of(20, -20, 90), Pose.of(3, 0, 0), Pose.of(0, 3, 0),
                    Pose.of(-20, 20, 180)}) {
                PlainTrial it = new PlainTrial(kind, Sees.PINPOINT, Pose.of(0, 0, 0), false, 6);
                it.arrives(it.robot.drive.goTo(goal), 3.8);
                it.assertAt(goal, kind == Kind.RUBBER ? 1.3 : 0.9, 1.5);
            }
        }
    }

    private static double between(Random r, double a, double b) {
        return a + (b - a) * r.nextDouble();
    }

    /** One of the paths that somebody might write, with stops, bends, hooks and turns. */
    private static Path any(int seed) {
        Random r = new Random(seed * 7919L + 12345);
        double x = between(r, -50, 50), y = between(r, -50, 50);
        PathBuilder path = Path.from(x, y, 45 * r.nextInt(8)).cornerRadius(4 * r.nextInt(3));
        for (int k = 1 + r.nextInt(3); k > 0; k--) {
            Vec2 to = Vec2.of(between(r, -55, 55), between(r, -55, 55)), bend = Vec2.of(between(r, -55, 55), between(r, -55, 55));
            if (r.nextInt(6) == 0) to = Vec2.of(x + between(r, -6, 6), y + between(r, -6, 6)); // only a few inches
            int shape = r.nextInt(3);
            if (shape == 0) path.curveTo(bend.x, bend.y, to.x, to.y);
            else if (shape == 1) path.through(bend, to);
            else path.lineTo(to.x, to.y);
            x = to.x;
            y = to.y;
            if (r.nextInt(2) == 0) path.turnTo(45 * r.nextInt(8));
        }
        return path.build();
    }

    @Test
    public void followsAnyPath() {
        for (int seed = 0; seed < 60; seed++) {
            Path path = any(seed);
            Kind kind = Kind.values()[seed % 5];
            PlainTrial it = new PlainTrial(kind, Sees.PINPOINT, path.start(), false, seed);
            double beside = drives(it, path, 20);
            assertTrue("path " + seed + ": " + beside + " in beside it on average, " + path, beside < 5);
            it.assertAt(path.end(), kind == Kind.RUBBER ? 2 : 1, 1.7);
        }
    }
}
