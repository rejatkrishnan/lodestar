package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Pose;

/** Something on the field that the robot must not touch: a box along the field's axes, or a circle. Inches. */
public final class Obstacle {
    public final String name;

    /** Middle, and half the size in each direction. */
    public final double x, y, halfX, halfY;

    /** Above 0 for a circle. */
    public final double radius;

    private Obstacle(String name, double x, double y, double halfX, double halfY, double radius) {
        this.name = name;
        this.x = x;
        this.y = y;
        this.halfX = halfX;
        this.halfY = halfY;
        this.radius = radius;
    }

    /** A box between two opposite corners. */
    public static Obstacle box(String name, double x0, double y0, double x1, double y1) {
        return new Obstacle(name, (x0 + x1) / 2, (y0 + y1) / 2, Math.abs(x1 - x0) / 2, Math.abs(y1 - y0) / 2, 0);
    }

    public static Obstacle circle(String name, double x, double y, double radius) {
        return new Obstacle(name, x, y, 0, 0, radius);
    }

    /** Inches from a point to the edge. Below 0 inside a circle, and 0 inside a box. */
    public double distanceTo(double px, double py) {
        double dx = Math.max(0, Math.abs(px - x) - halfX), dy = Math.max(0, Math.abs(py - y) - halfY);
        return Math.hypot(dx, dy) - radius;
    }

    /** True when a robot of this size, grown by {@code margin} on every side, would touch it. */
    public boolean touches(Pose robot, double length, double width, double margin) {
        double c = Math.cos(robot.heading), s = Math.sin(robot.heading);
        double dx = x - robot.x, dy = y - robot.y;
        double ahead = dx * c + dy * s, left = -dx * s + dy * c;
        double a = length / 2 + margin, b = width / 2 + margin;
        if (radius > 0) {
            double ox = Math.max(0, Math.abs(ahead) - a), oy = Math.max(0, Math.abs(left) - b);
            return ox * ox + oy * oy < radius * radius;
        }
        // Two boxes are apart when some side of one of them has the other box completely behind it.
        double ac = Math.abs(c), as = Math.abs(s);
        return Math.abs(dx) < halfX + a * ac + b * as
                && Math.abs(dy) < halfY + a * as + b * ac
                && Math.abs(ahead) < a + halfX * ac + halfY * as
                && Math.abs(left) < b + halfX * as + halfY * ac;
    }

    /** The same thing on the other alliance's side. */
    public Obstacle rotated() {
        return new Obstacle(name, -x, -y, halfX, halfY, radius);
    }

    @Override
    public String toString() {
        return name + " at " + Math.round(x) + ", " + Math.round(y);
    }
}
