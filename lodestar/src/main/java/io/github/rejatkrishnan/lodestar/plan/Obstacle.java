package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import java.util.Arrays;

/** Something on the field that the robot must not touch: a box along the field's axes, a circle, or another shape without dents. Inches. */
public final class Obstacle {
    public final String name;

    /** Middle, and half the size in each direction. */
    public final double x, y, halfX, halfY;

    /** Above 0 for a circle. */
    public final double radius;

    /** Its corners, one after another counterclockwise, or only the middle of a circle. */
    final double[] cornersX, cornersY;

    /** Which way the side from each corner to the next one looks. */
    final double[] looksX, looksY;

    /** Nothing of it is farther away from its middle than this. */
    final double farthest;

    /** Below, right, above and left. */
    private static final double[] BOX_LOOKS_X = {0, 1, 0, -1}, BOX_LOOKS_Y = {-1, 0, 1, 0};

    private Obstacle(String name, double[] cornersX, double[] cornersY, double radius, boolean isBox) {
        this.name = name;
        this.cornersX = cornersX;
        this.cornersY = cornersY;
        this.radius = radius;
        int n = cornersX.length;
        double x0 = cornersX[0], x1 = x0, y0 = cornersY[0], y1 = y0, most = 0;
        for (int i = 1; i < n; i++) {
            x0 = Math.min(x0, cornersX[i]);
            x1 = Math.max(x1, cornersX[i]);
            y0 = Math.min(y0, cornersY[i]);
            y1 = Math.max(y1, cornersY[i]);
        }
        x = (x0 + x1) / 2;
        y = (y0 + y1) / 2;
        halfX = (x1 - x0) / 2;
        halfY = (y1 - y0) / 2;
        looksX = isBox ? BOX_LOOKS_X : new double[n];
        looksY = isBox ? BOX_LOOKS_Y : new double[n];
        for (int i = 0; i < n; i++) {
            most = Math.max(most, Math.hypot(cornersX[i] - x, cornersY[i] - y));
            if (isBox || n == 1) continue;
            double toX = cornersX[(i + 1) % n] - cornersX[i], toY = cornersY[(i + 1) % n] - cornersY[i], inches = Math.hypot(toX, toY);
            looksX[i] = toY / inches;
            looksY[i] = -toX / inches;
        }
        farthest = most + radius;
    }

    /** A box between two opposite corners. */
    public static Obstacle box(String name, double x0, double y0, double x1, double y1) {
        if (x0 == x1 && y0 == y1) return circle(name, x0, y0, 0);
        if (x0 == x1 || y0 == y1) return shape(name, x0, y0, x1, y1);
        double left = Math.min(x0, x1), right = Math.max(x0, x1), low = Math.min(y0, y1), high = Math.max(y0, y1);
        return new Obstacle(name, new double[] {left, right, right, left}, new double[] {low, low, high, high}, 0, true);
    }

    public static Obstacle circle(String name, double x, double y, double radius) {
        return new Obstacle(name, new double[] {x}, new double[] {y}, radius, false);
    }

    /**
     * Any shape without dents, such as a wall that stands at an angle. If it has a dent, use two of them.
     *
     * <pre>{@code Obstacle.shape("ramp", 10, 10, 30, 10, 20, 25)}</pre>
     *
     * @param corners x and y of a corner, x and y of the next one, and so on, in any order
     */
    public static Obstacle shape(String name, double... corners) {
        int n = corners.length / 2, first = 0, size = 0;
        for (int i = 1; i < n; i++) {
            double more = corners[2 * i] - corners[2 * first];
            if (more < 0 || more == 0 && corners[2 * i + 1] < corners[2 * first + 1]) first = i;
        }
        double[] x = new double[n], y = new double[n];
        // A string pulled tight around the corners goes from one to that which lies the farthest to the right from there.
        int at = first;
        do {
            int next = -1;
            double nextX = 0, nextY = 0;
            for (int i = 0; i < n; i++) {
                double toX = corners[2 * i] - corners[2 * at], toY = corners[2 * i + 1] - corners[2 * at + 1];
                double left = nextX * toY - nextY * toX;
                if (toX == 0 && toY == 0) continue;
                if (next >= 0 && (left > 0 || left == 0 && Math.hypot(toX, toY) <= Math.hypot(nextX, nextY))) continue;
                next = i;
                nextX = toX;
                nextY = toY;
            }
            if (next < 0 || corners.length % 2 != 0) {
                throw new IllegalArgumentException("The shape \"" + name + "\" needs x and y of each corner, and at least two corners.");
            }
            x[size] = corners[2 * at];
            y[size++] = corners[2 * at + 1];
            at = next;
        } while (at != first && size < n);
        return new Obstacle(name, Arrays.copyOf(x, size), Arrays.copyOf(y, size), 0, false);
    }

    /** Its corners, one after another counterclockwise. A circle has none. */
    public Vec2[] corners() {
        Vec2[] all = new Vec2[isRound() ? 0 : cornersX.length];
        for (int i = 0; i < all.length; i++) all[i] = new Vec2(cornersX[i], cornersY[i]);
        return all;
    }

    boolean isRound() {
        return cornersX.length == 1;
    }

    private boolean isBox() {
        return looksX == BOX_LOOKS_X;
    }

    /** Inches from a point to the edge. Below 0 inside a circle, and 0 inside of anything else. */
    public double distanceTo(double px, double py) {
        if (isRound() || isBox()) {
            double dx = Math.max(0, Math.abs(px - x) - halfX), dy = Math.max(0, Math.abs(py - y) - halfY);
            return Math.sqrt(dx * dx + dy * dy) - radius; // Math.hypot is slow on Android, and this runs very often
        }
        double least = Double.MAX_VALUE;
        for (int i = 0, n = cornersX.length; i < n; i++) { // the closest one of the sides that look to the point
            if ((px - cornersX[i]) * looksX[i] + (py - cornersY[i]) * looksY[i] < 0) continue;
            int next = i + 1 < n ? i + 1 : 0;
            least = Math.min(least, squaredToLine(px, py, cornersX[i], cornersY[i], cornersX[next], cornersY[next]));
        }
        return least == Double.MAX_VALUE ? 0 : Math.sqrt(least);
    }

    /** Whether a point is at least so many inches away from this. */
    boolean isAway(double px, double py, double inches) {
        double dx = px - x, dy = py - y, far = inches + farthest;
        return dx * dx + dy * dy >= far * far || distanceTo(px, py) >= inches;
    }

    /** True when a robot of this size, grown by {@code margin} on every side, would touch it. */
    public boolean touches(Pose robot, double length, double width, double margin) {
        return clearance(robot, length + 2 * margin, width + 2 * margin) < 0;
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
        if (isRound()) {
            if (ahead < 0 && left < 0) return Math.max(ahead, left) - radius;
            ahead = Math.max(0, ahead);
            left = Math.max(0, left);
            return Math.sqrt(ahead * ahead + left * left) - radius;
        }
        // Two things without dents are as far apart as the widest gap that some side of one of them has in front of it.
        double ac = Math.abs(c), as = Math.abs(s);
        if (isBox()) {
            double alongX = Math.abs(dx) - halfX - reach * ac - side * as, alongY = Math.abs(dy) - halfY - reach * as - side * ac;
            return Math.max(Math.max(alongX, alongY), Math.max(ahead - halfX * ac - halfY * as, left - halfX * as - halfY * ac));
        }
        double most = -Double.MAX_VALUE, front = -most, back = most, leftEnd = most, rightEnd = -most;
        for (int i = 0; i < cornersX.length; i++) {
            double ox = cornersX[i] - rx, oy = cornersY[i] - ry, onward = ox * c + oy * s, aside = oy * c - ox * s;
            front = Math.min(front, onward);
            back = Math.max(back, onward);
            rightEnd = Math.min(rightEnd, aside);
            leftEnd = Math.max(leftEnd, aside);
            double lx = looksX[i], ly = looksY[i];
            most = Math.max(most, -ox * lx - oy * ly - reach * Math.abs(lx * c + ly * s) - side * Math.abs(ly * c - lx * s));
        }
        return Math.max(most, Math.max(Math.max(front, -back) - reach, Math.max(rightEnd, -leftEnd) - side));
    }

    /** Inches between the edge of this and a straight line from (x0, y0) to (x1, y1). 0 if the line goes through this. */
    double distanceToLine(double x0, double y0, double x1, double y1) {
        if (isRound()) return Math.max(0, Math.sqrt(squaredToLine(x, y, x0, y0, x1, y1)) - radius);
        // The part of the line that is behind each side.
        double from = 0, to = 1;
        for (int i = 0; i < cornersX.length; i++) {
            double one = (x0 - cornersX[i]) * looksX[i] + (y0 - cornersY[i]) * looksY[i];
            double other = (x1 - cornersX[i]) * looksX[i] + (y1 - cornersY[i]) * looksY[i];
            if (one > 0 && other > 0) to = -1;
            else if (one > 0) from = Math.max(from, one / (one - other));
            else if (other > 0) to = Math.min(to, one / (one - other));
        }
        boolean isFlat = cornersX.length == 2; // it has no sides at its ends
        if (from <= to && (!isFlat || distanceTo(x0 + from * (x1 - x0), y0 + from * (y1 - y0)) < 1e-9)) return 0;
        double least = Math.min(distanceTo(x0, y0), distanceTo(x1, y1)), squared = least * least;
        for (int i = 0; i < cornersX.length; i++) squared = Math.min(squared, squaredToLine(cornersX[i], cornersY[i], x0, y0, x1, y1));
        return Math.sqrt(squared);
    }

    /** Whether such a line is at least so many inches away from this. */
    boolean isAwayFromLine(double x0, double y0, double x1, double y1, double inches) {
        double far = inches + farthest;
        return squaredToLine(x, y, x0, y0, x1, y1) >= far * far || distanceToLine(x0, y0, x1, y1) >= inches;
    }

    /** The square of the inches from a point to the closest one on a line between two others. */
    private static double squaredToLine(double px, double py, double x0, double y0, double x1, double y1) {
        double dx = x1 - x0, dy = y1 - y0, squared = dx * dx + dy * dy;
        double t = squared < 1e-18 ? 0 : Math.max(0, Math.min(1, ((px - x0) * dx + (py - y0) * dy) / squared));
        double ex = x0 + t * dx - px, ey = y0 + t * dy - py;
        return ex * ex + ey * ey;
    }

    /** The same thing on the other alliance's side. */
    public Obstacle rotated() {
        int n = cornersX.length;
        double[] otherX = new double[n], otherY = new double[n];
        for (int i = 0; i < n; i++) { // a box begins with its corner below on the left
            int from = isBox() ? (i + 2) % n : i;
            otherX[i] = -cornersX[from];
            otherY[i] = -cornersY[from];
        }
        return new Obstacle(name, otherX, otherY, radius, isBox());
    }

    @Override
    public String toString() {
        return name + " at " + Math.round(x) + ", " + Math.round(y);
    }
}
