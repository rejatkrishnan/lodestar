package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.season.Game;
import java.util.List;
import java.util.Random;

/** The outline of a robot between everything that stands on a field. */
public final class Outline {
    private static final double WALL = Game.FIELD_WALL;

    private final double length, width;
    private final List<Obstacle> things;

    public Outline(double length, double width, List<Obstacle> things) {
        this.length = length;
        this.width = width;
        this.things = things;
    }

    /** Inches between the robot and whatever is closest to it. About -1 if it touches something, or how far it reaches into a wall. */
    public double room(Pose at) {
        double c = Math.cos(at.heading), s = Math.sin(at.heading), least = Double.MAX_VALUE;
        for (int i = 0; i < 4; i++) {
            double ahead = (i < 2 ? length : -length) / 2, left = (i % 2 == 0 ? width : -width) / 2;
            double x = at.x + ahead * c - left * s, y = at.y + ahead * s + left * c;
            least = Math.min(least, WALL - Math.max(Math.abs(x), Math.abs(y)));
            for (Obstacle o : things) if (o.radius == 0) least = Math.min(least, o.distanceTo(x, y)); // corners of the robot
        }
        for (Obstacle o : things) {
            if (o.touches(at, length - 0.3, width - 0.3, 0)) return -1;
            for (Vec2 corner : o.radius > 0 ? new Vec2[] {new Vec2(o.x, o.y)} : o.corners()) {
                double dx = corner.x - at.x, dy = corner.y - at.y;
                double ahead = Math.abs(dx * c + dy * s) - length / 2, left = Math.abs(dy * c - dx * s) - width / 2;
                least = Math.min(least, Math.hypot(Math.max(0, ahead), Math.max(0, left)) - o.radius);
            }
        }
        return least;
    }

    /** The same for the narrowest place on a way. */
    public double room(Path way) {
        double least = Double.MAX_VALUE;
        for (Path leg : way.legs()) for (int i = 0; i <= 400; i++) least = Math.min(least, room(leg.poseAt(i / 400.0)));
        return least;
    }

    /** Any place where the robot can be. Every third time, it stands flat at a wall. */
    public Pose anywhere(Random random) {
        while (true) {
            double x = 128 * random.nextDouble() - 64, y = 128 * random.nextDouble() - 64;
            Pose p = new Pose(x, y, 2 * Math.PI * random.nextDouble() - Math.PI);
            if (random.nextInt(3) == 0) {
                int side = random.nextInt(4);
                double ahead = WALL - length / 2 - 1e-6;
                p = side == 0 ? Pose.of(ahead, y, 180) : side == 1 ? Pose.of(-ahead, y, 180) : side == 2 ? Pose.of(x, ahead, 90) : Pose.of(x, -ahead, 90);
            }
            if (room(p) >= 0) return p;
        }
    }
}
