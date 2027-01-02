package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.PlainRobot.Kind;
import io.github.rejatkrishnan.lodestar.PlainRobot.Sees;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.path.Path;
import org.junit.Test;

/** Dust on the tiles takes away half of the grip. A robot with plain wheels feels that in its first turns, and drives more gently. */
public class SlipperyFloorTest {
    private static final Path S = Path.from(-50, -20, 0).curveTo(0, -20, 0, 0).curveTo(0, 20, 50, 20).build();
    private static final Path CORNER = Path.from(-50, -50, 90).lineTo(-50, 10).turnTo(0).lineTo(10, 10).lineTo(30, 40).turnTo(180).build();

    @Test
    public void believesInTheUsualFloor() {
        for (Sees sees : Sees.values()) {
            for (Kind kind : Kind.values()) {
                for (Path path : new Path[] {S, CORNER}) {
                    PlainTrial it = new PlainTrial(kind, sees, path.start(), false, 1);
                    it.eachLoop(() -> assertEquals(it.state(), 1, it.follower().floorGrip(), 0));
                    it.arrives(it.robot.drive.follow(path), 20);
                }
            }
        }
    }

    @Test
    public void feelsASlipperyFloor() {
        for (Sees sees : new Sees[] {Sees.PINPOINT, Sees.THREE_WHEELS, Sees.OTOS}) {
            for (Kind kind : Kind.values()) {
                if (kind == Kind.RUBBER) continue;
                for (double floor : new double[] {0.5, 0.35}) {
                    for (Path path : new Path[] {S, CORNER}) {
                        PlainTrial it = new PlainTrial(kind, sees, path.start(), false, 1, c -> c.grip *= floor);
                        double[] least = {1};
                        it.eachLoop(() -> least[0] = Math.min(least[0], it.follower().floorGrip()));
                        it.arrives(it.robot.drive.follow(path), 15);
                        it.assertAt(path.end(), 1.2, 2);
                        // In gentle bends, and with belts to all four wheels, half the grip is often enough, so nothing slips.
                        if (floor == 0.5 && (path == S || kind == Kind.BELTS)) continue;
                        String says = "believes in " + it.follower().floorGrip() + " at the end, and in " + least[0] + " once, on " + floor + ", " + sees;
                        assertTrue(says + " " + it.state(), least[0] > 0.18 && least[0] < floor + 0.2 && it.follower().floorGrip() > floor - 0.1);
                    }
                }
            }
        }
    }

    /** The wheels of such a robot slip, and nothing tells it. It still has to get to the end of its path. */
    @Test
    public void getsThereWithNothingButDriveEncoders() {
        for (Kind kind : new Kind[] {Kind.FOUR_MOTORS, Kind.BELTS}) {
            for (Path path : new Path[] {S, CORNER}) {
                PlainTrial it = new PlainTrial(kind, Sees.ENCODERS, path.start(), false, 1, c -> c.grip *= 0.5);
                it.arrives(it.robot.drive.follow(path), 15);
                it.assertAt(path.end(), 2, 4);
                assertEquals(1, it.follower().floorGrip(), 0);
            }
        }
    }

    /** The next tiles may be clean again. Motors that can't push hard take longer to show that. */
    @Test
    public void noticesThatTheFloorHoldsAgain() {
        Pose[] places = {Pose.of(30, 40, 180), Pose.of(-40, 45, 90), Pose.of(-45, 5, 0), Pose.of(40, -45, 45), Pose.of(-50, -50, 90)};
        for (Kind kind : Kind.values()) {
            PlainTrial it = new PlainTrial(kind, Sees.PINPOINT, CORNER.start(), false, 2, c -> c.grip *= 0.4);
            double usual = it.hardware.sim.config.grip / 0.4;
            it.arrives(it.robot.drive.follow(CORNER), 20);
            if (kind != Kind.RUBBER) assertTrue(it.state(), it.follower().floorGrip() < 0.6);
            it.hardware.sim.config.grip = usual;
            for (int i = 1; i < places.length; i++) {
                it.arrives(it.robot.drive.follow(Path.from(it.robot.drive.pose()).lineTo(places[i]).build()), 20);
            }
            assertEquals(it.state(), 1, it.follower().floorGrip(), 0);
        }
    }

    /** Going back and forth on a straight line says the least about the floor. */
    @Test
    public void noticesThatAlsoOnStraightLines() {
        for (Kind kind : Kind.values()) {
            PlainTrial it = new PlainTrial(kind, Sees.PINPOINT, CORNER.start(), false, 2, c -> c.grip *= 0.4);
            double usual = it.hardware.sim.config.grip / 0.4;
            it.arrives(it.robot.drive.follow(CORNER), 20);
            it.hardware.sim.config.grip = usual;
            Path back = Path.from(CORNER.end()).lineTo(-40, 40).build(), there = Path.from(back.end()).lineTo(30, 40).build();
            for (int i = 0; i < 12; i++) it.arrives(it.robot.drive.follow(i % 2 == 0 ? back : there), 20);
            assertEquals(it.state(), 1, it.follower().floorGrip(), 0);
        }
    }
}
