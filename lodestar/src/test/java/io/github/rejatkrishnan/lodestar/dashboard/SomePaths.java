package io.github.rejatkrishnan.lodestar.dashboard;

import static io.github.rejatkrishnan.lodestar.command.Commands.nothing;

import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.path.Path;

/** Paths written in the ways teams write them. {@link PathCodeTest} reads this file and compares what it finds with what Java makes of it. */
class SomePaths extends Spots {
    static final Pose START = Pose.of(-61.6, -10, 0);
    static final Pose ROW = new Pose(-30, -48, Math.toRadians(270));
    static final Vec2 SIDE = Vec2.of(-52, -30.5);
    static final int SHELF = -40, STEP = 7;
    static final double SLOW = 22, GAP = 4.5;
    private static final boolean LONG_WAY = GAP > 4 && STEP != 3;

    private final Alliance alliance = Alliance.RED;

    final Path straight = Path.from(START).lineTo(-44, -12.75).build();

    final Path numbers = Path.from(60, -40, 180)
            .lineTo(30, -45) // a comment with a ) in it, and ".lineTo(1, 2)
            .turnTo(-90)
            .lineTo(+10.5, -4_5.0, 3e1)
            .build();

    final Path curves = Path.from(START).curveTo(-44, -36, ROW.x, ROW.y).turnTo(ROW.headingDegrees())
            .curveTo(CORNER, Vec2.of(-5, -30), SIDE, new Vec2(-60, 0)).build();

    final Path past = Path.from(ROW).through(SIDE, Vec2.of(-50, SHELF + 45), Vec2.of(-20, 20.25)).faceForward()
            .lineTo(12, 40).gentle(0.8).build();

    final Path back = Path.after(curves).lineTo(CORNER.x + 2 * GAP, LANE).faceBackward().maxSpeed(SLOW)
            .doAt(0.25, nothing()).doAt(3 / 4.0, () -> { })
            .lineTo(SHELF / STEP, lane()).cornerRadius(0).fullSpeed()
            .lineTo(-(SHELF + 10) - STEP % 4, LONG_WAY ? 50 : 20).facePoint(0, 0)
            .build();

    final Path turned = alliance.path(Path.from(START).lineTo(ROW.withHeadingDegrees(45)).build());

    final Path other = Path.after(turned.rotated()).lineTo(alliance.pose(Spots.CORNER)).keepHeading().dontStop().build();

    Path aside() {
        return shift(START, STEP);
    }

    Path further() {
        double by = 2.5 * STEP;
        Pose from = Pose.of(-20, -55 + by, 0);
        return shift(from, Math.max(by, GAP));
    }

    private Path shift(Pose from, double by) {
        double y = from.y + by;
        return Path.from(from).lineTo(from.x + Math.hypot(3, 4), y).build();
    }
}
