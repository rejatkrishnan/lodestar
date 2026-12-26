package io.github.rejatkrishnan.lodestar.geometry;

import java.util.Locale;

/** A point or direction on the field, in inches. */
public final class Vec2 {
    public static final Vec2 ZERO = new Vec2(0, 0);

    public final double x;
    public final double y;

    public Vec2(double x, double y) {
        this.x = x;
        this.y = y;
    }

    public static Vec2 of(double x, double y) {
        return new Vec2(x, y);
    }

    public Vec2 plus(Vec2 o) {
        return new Vec2(x + o.x, y + o.y);
    }

    public Vec2 minus(Vec2 o) {
        return new Vec2(x - o.x, y - o.y);
    }

    public Vec2 times(double k) {
        return new Vec2(x * k, y * k);
    }

    /** False if one of its numbers is none, such as after a division by zero. */
    public boolean isFinite() {
        return !(Double.isNaN(x + y) || Double.isInfinite(x + y));
    }

    public double dot(Vec2 o) {
        return x * o.x + y * o.y;
    }

    public double cross(Vec2 o) {
        return x * o.y - y * o.x;
    }

    public double norm() {
        return Math.hypot(x, y);
    }

    public double angle() {
        return Math.atan2(y, x);
    }

    public Vec2 unit() {
        double n = norm();
        return n < 1e-12 ? new Vec2(1, 0) : new Vec2(x / n, y / n);
    }

    public Vec2 rotate(double radians) {
        double c = Math.cos(radians), s = Math.sin(radians);
        return new Vec2(x * c - y * s, x * s + y * c);
    }

    public double distanceTo(Vec2 o) {
        return Math.hypot(x - o.x, y - o.y);
    }

    /** This point turned half way around the center of the field. See {@link Pose#rotated()}. */
    public Vec2 rotated() {
        return new Vec2(-x, -y);
    }

    /** This point reflected across the line between the alliances. See {@link Pose#mirrored()}. */
    public Vec2 mirrored() {
        return new Vec2(x, -y);
    }

    @Override
    public String toString() {
        return String.format(Locale.US, "(%.2f, %.2f)", x, y);
    }
}
