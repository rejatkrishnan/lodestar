package io.github.rejatkrishnan.lodestar;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;

/**
 * Lets you write every position once, for red, and use it for both alliances.
 *
 * <pre>{@code
 * Path red = Path.from(61.7, -12.75, 180).lineTo(44, -12.75).build();
 * robot.drive.follow(alliance.path(red))      // blue drives from (-61.7, 12.75) to (-44, 12.75)
 * }</pre>
 *
 * <p>It turns positions half way around the center of the field, which is how the BIOBUZZ field repeats.
 */
public enum Alliance {
    RED, BLUE;

    /** A path written for red, turned around for blue. */
    public Path path(Path red) {
        return this == RED ? red : red.rotated();
    }

    /** A pose written for red, turned around for blue. */
    public Pose pose(Pose red) {
        return this == RED ? red : red.rotated();
    }

    /** A pose written for red, turned around for blue. Inches and degrees. */
    public Pose pose(double x, double y, double headingDegrees) {
        return pose(Pose.of(x, y, headingDegrees));
    }

    /** A point written for red, turned around for blue. */
    public Vec2 point(double x, double y) {
        return this == RED ? new Vec2(x, y) : new Vec2(-x, -y);
    }

    /** Something that stands on the field, written for red and turned around for blue. See {@link Drive#avoid}. */
    public Obstacle obstacle(Obstacle red) {
        return this == RED ? red : red.rotated();
    }

    /** The direction this alliance's drivers look across the field, in degrees. */
    public double driverFacing() {
        return this == RED ? 90 : -90;
    }
}
