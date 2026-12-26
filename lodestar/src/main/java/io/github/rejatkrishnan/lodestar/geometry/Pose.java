package io.github.rejatkrishnan.lodestar.geometry;

import java.util.Locale;

/**
 * A position on the field in inches plus the direction the robot faces.
 *
 * <p>Lodestar uses the official FTC field frame. Stand at the center of the red wall and look
 * across the field: +x points to your right, +y points away from you toward the blue wall, and the
 * origin is the center of the field. Headings are counter-clockwise, so a robot at 0 degrees faces +x
 * and a robot at 90 degrees faces the blue wall.
 *
 * <p>Headings are stored in radians. Almost everyone wants degrees, so create poses with {@link
 * #degrees(double, double, double)} (or the shorter {@link #of}) and read them with {@link
 * #headingDegrees()}.
 */
public final class Pose {
    public static final Pose ZERO = new Pose(0, 0, 0);

    /** Inches. */
    public final double x;

    /** Inches. */
    public final double y;

    /** Radians, counter-clockwise from +x. */
    public final double heading;

    /** Creates a pose from a heading in RADIANS. Use {@link #of} for degrees. */
    public Pose(double x, double y, double headingRadians) {
        this.x = x;
        this.y = y;
        this.heading = headingRadians;
    }

    /** A pose at (x, y) inches facing {@code headingDegrees}. */
    public static Pose of(double x, double y, double headingDegrees) {
        return new Pose(x, y, Math.toRadians(headingDegrees));
    }

    /** The same as {@link #of}, spelled out. */
    public static Pose degrees(double x, double y, double headingDegrees) {
        return of(x, y, headingDegrees);
    }

    public Vec2 position() {
        return new Vec2(x, y);
    }

    /** The heading in degrees, between -180 and 180. */
    public double headingDegrees() {
        return Math.toDegrees(Angles.wrap(heading));
    }

    public Pose withHeadingDegrees(double degrees) {
        return new Pose(x, y, Math.toRadians(degrees));
    }

    public Pose withPosition(double newX, double newY) {
        return new Pose(newX, newY, heading);
    }

    /** This pose moved by {@code local}, where local.x is forward and local.y is left of this pose. */
    public Pose plusLocal(Pose local) {
        double c = Math.cos(heading), s = Math.sin(heading);
        return new Pose(
                x + local.x * c - local.y * s, y + local.x * s + local.y * c, heading + local.heading);
    }

    /** Where {@code other} is, seen from this pose: x is forward, y is left. */
    public Pose relativeTo(Pose origin) {
        double c = Math.cos(origin.heading), s = Math.sin(origin.heading);
        double dx = x - origin.x, dy = y - origin.y;
        return new Pose(dx * c + dy * s, -dx * s + dy * c, Angles.wrap(heading - origin.heading));
    }

    public double distanceTo(Pose other) {
        return Math.hypot(x - other.x, y - other.y);
    }

    public double distanceTo(Vec2 point) {
        return Math.hypot(x - point.x, y - point.y);
    }

    /** The smallest angle between the two headings, in degrees, always positive. */
    public double headingErrorDegrees(Pose other) {
        return Math.abs(Math.toDegrees(Angles.wrap(heading - other.heading)));
    }

    /** The field direction, in radians, from this position to a point. */
    public double angleTo(Vec2 point) {
        return Math.atan2(point.y - y, point.x - x);
    }

    /**
     * This pose turned half way around the center of the field. A field that looks the same from both
     * alliances after a half turn (BIOBUZZ and INTO THE DEEP do) lets you write an autonomous
     * once for red and use {@code rotated()} for blue.
     */
    public Pose rotated() {
        return new Pose(-x, -y, Angles.wrap(heading + Math.PI));
    }

    /** This pose reflected across the line between the alliances, for mirror-image fields such as DECODE. */
    public Pose mirrored() {
        return new Pose(x, -y, Angles.wrap(-heading));
    }

    /** False if one of its numbers is none, such as after a division by zero. */
    public boolean isFinite() {
        return !(Double.isNaN(x + y + heading) || Double.isInfinite(x + y + heading));
    }

    @Override
    public String toString() {
        return String.format(Locale.US, "(%.2f, %.2f, %.1f deg)", x, y, headingDegrees());
    }
}
