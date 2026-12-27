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
        return Math.sqrt(dx * dx + dy * dy) - radius; // Math.hypot is slow on Android, and this runs very often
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

    /**
     * Inches between the outline of a robot and this. Below 0, they overlap by so many inches. Where one corner points at another one, they
     * are a little farther apart than this says.
     */
    public double clearance(Pose robot, double length, double width) {
        return clearance(robot.x, robot.y, Math.cos(robot.heading), Math.sin(robot.heading), length / 2, width / 2);
    }

    /** The same for a robot at (rx, ry) whose heading has this cosine and sine, and that reaches so far ahead and to the side. */
    double clearance(double rx, double ry, double c, double s, double reach, double side) {
        double dx = x - rx, dy = y - ry, ahead = Math.abs(dx * c + dy * s) - reach, left = Math.abs(dy * c - dx * s) - side;
        if (radius > 0) {
            if (ahead < 0 && left < 0) return Math.max(ahead, left) - radius;
            ahead = Math.max(0, ahead);
            left = Math.max(0, left);
            return Math.sqrt(ahead * ahead + left * left) - radius;
        }
        // Two boxes are as far apart as the widest gap that some side of one of them has in front of it.
        double ac = Math.abs(c), as = Math.abs(s);
        double alongX = Math.abs(dx) - halfX - reach * ac - side * as, alongY = Math.abs(dy) - halfY - reach * as - side * ac;
        return Math.max(Math.max(alongX, alongY), Math.max(ahead - halfX * ac - halfY * as, left - halfX * as - halfY * ac));
    }

    /** Inches between the edge of this and a straight line from (x0, y0) to (x1, y1). 0 if the line goes through this. */
    double distanceToLine(double x0, double y0, double x1, double y1) {
        if (radius > 0) return Math.max(0, fromLine(x, y, x0, y0, x1, y1) - radius);
        double ax = x0 - x, ay = y0 - y, bx = x1 - x, by = y1 - y;
        // The part of the line that is between the two sides of the box, first along x and then along y.
        double from = 0, to = 1;
        for (int k = 0; k < 2; k++) {
            double a = k == 0 ? ax : ay, way = (k == 0 ? bx : by) - a, half = k == 0 ? halfX : halfY;
            if (Math.abs(way) < 1e-12) {
                if (Math.abs(a) > half) to = -1;
                continue;
            }
            double one = (-half - a) / way, other = (half - a) / way;
            from = Math.max(from, Math.min(one, other));
            to = Math.min(to, Math.max(one, other));
        }
        if (from <= to) return 0;
        double least = Math.min(distanceTo(x0, y0), distanceTo(x1, y1));
        for (int i = 0; i < 4; i++) {
            least = Math.min(least, fromLine(i < 2 ? halfX : -halfX, i % 2 == 0 ? halfY : -halfY, ax, ay, bx, by));
        }
        return least;
    }

    /** Inches from a point to the closest one on a line between two others. */
    private static double fromLine(double px, double py, double x0, double y0, double x1, double y1) {
        double dx = x1 - x0, dy = y1 - y0, squared = dx * dx + dy * dy;
        double t = squared < 1e-18 ? 0 : Math.max(0, Math.min(1, ((px - x0) * dx + (py - y0) * dy) / squared));
        double ex = x0 + t * dx - px, ey = y0 + t * dy - py;
        return Math.sqrt(ex * ex + ey * ey);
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
