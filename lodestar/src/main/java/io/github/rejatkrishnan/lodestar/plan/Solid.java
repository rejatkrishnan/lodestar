package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Pose;

/**
 * Something solid on the field as it really is: a box that stands on the floor or hangs above it, and that may lean, such as a leg of a frame.
 * All in inches.
 *
 * <p>An {@link Obstacle} is what a robot stays away from when it looks for a way. This is what a camera sees, and what the simulated robot runs into.
 *
 * <pre>{@code Solid.box("leg", 18.8, 24, 1.1, 1.1).leaning(-0.45, -0.27)}</pre>
 */
public final class Solid {
    public final String name;

    /** Its middle, where it stands on the floor. Or where it would, if it went on down to the floor. */
    public final double x, y;

    /** Half its length and width, and which way its length points, in radians. */
    final double halfLength, halfWidth, heading;

    /** How high above the floor it begins, and where it ends. */
    final double from, to;

    /** For each inch further up, it is so many inches further along x and y. */
    final double leansX, leansY;

    /** It is a ball, as thick as this is long. */
    final boolean isBall;

    /** Which one, or null if that is not known. */
    public final BallKind kind;

    private Solid(
            String name, Pose at, double halfLength, double halfWidth, double from, double to, double leansX, double leansY, boolean isBall,
            BallKind kind) {
        this.name = name;
        this.x = at.x;
        this.y = at.y;
        this.heading = at.heading;
        this.halfLength = halfLength;
        this.halfWidth = halfWidth;
        this.from = from;
        this.to = to;
        this.leansX = leansX;
        this.leansY = leansY;
        this.isBall = isBall;
        this.kind = kind;
    }

    /** Stands on the floor with its middle at a place, and is higher than any robot. It is so long along x, and so wide along y. */
    public static Solid box(String name, double x, double y, double length, double width) {
        return box(name, new Pose(x, y, 0), length, width);
    }

    /** The same for something that is turned, such as a robot. */
    public static Solid box(String name, Pose at, double length, double width) {
        return new Solid(name, at, length / 2, width / 2, 0, Double.POSITIVE_INFINITY, 0, 0, false, null);
    }

    /** A colored ball that lies on the floor there, so many inches thick. */
    public static Solid ball(double x, double y, double thick) {
        return new Solid("ball", new Pose(x, y, 0), thick / 2, thick / 2, 0, thick, 0, 0, true, null);
    }

    /** The same for a ball that a camera knows. */
    public static Solid ball(double x, double y, BallKind kind) {
        return new Solid(kind.name, new Pose(x, y, 0), kind.thick / 2, kind.thick / 2, 0, kind.thick, 0, 0, true, kind);
    }

    /** It begins so many inches above the floor, and ends there. */
    public Solid between(double lower, double upper) {
        return new Solid(name, new Pose(x, y, heading), halfLength, halfWidth, lower, upper, leansX, leansY, isBall, kind);
    }

    /** It leans: for each inch further up, it is so many inches further along x and y. */
    public Solid leaning(double alongX, double alongY) {
        return new Solid(name, new Pose(x, y, heading), halfLength, halfWidth, from, to, alongX, alongY, isBall, kind);
    }

    /** Whether it leans at all. */
    boolean leans() {
        return leansX != 0 || leansY != 0;
    }

    /**
     * Inches between its middle line and a line of sight, which goes down from a lens to a place on the floor. All places are x, y and the height.
     *
     * @param enough it doesn't have to be exact if it is more than this
     */
    double from(double lensX, double lensY, double lensUp, double floorX, double floorY, double enough) {
        double ux = floorX - lensX, uy = floorY - lensY, flat = Math.sqrt(ux * ux + uy * uy);
        double wx = lensX - x, wy = lensY - y, lower = (wy * ux - wx * uy) / flat, upper = lower + (leansX * uy - leansY * ux) / flat * lensUp;
        // How far beside the line it stands on the floor, and how far it is beside it as high up as the lens
        if (lower * upper > 0 && Math.min(Math.abs(lower), Math.abs(upper)) > enough) return Double.POSITIVE_INFINITY;
        double wz = lensUp, uz = -lensUp;
        double uu = ux * ux + uy * uy + uz * uz, uv = ux * leansX + uy * leansY + uz, vv = leansX * leansX + leansY * leansY + 1;
        double uw = ux * wx + uy * wy + uz * wz, vw = leansX * wx + leansY * wy + wz, both = uu * vv - uv * uv;
        double along = both < 1e-9 ? 0 : Math.max(0, Math.min(1, (uv * vw - vv * uw) / both));
        double up = Math.max(from, Math.min(to, (uv * along + vw) / vv));
        along = Math.max(0, Math.min(1, (uv * up - uw) / uu));
        double dx = wx + along * ux - leansX * up, dy = wy + along * uy - leansY * up, dz = wz + along * uz - up;
        return Math.sqrt(dx * dx + dy * dy + dz * dz);
    }

    /** What of it is in the way of a robot of this height, or null if that fits underneath. */
    public Obstacle below(double height) {
        if (from >= height) return null;
        double c = Math.cos(heading), s = Math.sin(heading), upper = Math.min(to, height);
        double[] corners = new double[leans() ? 16 : 8];
        for (int i = 0; i < corners.length / 2; i++) {
            double ahead = (i & 1) == 0 ? halfLength : -halfLength, left = (i & 2) == 0 ? halfWidth : -halfWidth, up = i < 4 ? from : upper;
            corners[2 * i] = x + leansX * up + ahead * c - left * s;
            corners[2 * i + 1] = y + leansY * up + ahead * s + left * c;
        }
        return Obstacle.shape(name, corners);
    }

    @Override
    public String toString() {
        return name + " at " + Math.round(x) + ", " + Math.round(y);
    }
}
