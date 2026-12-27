package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import java.util.ArrayList;
import java.util.List;

/**
 * Finds things that stand on the floor in a picture.
 *
 * <p>FTC robots come in every shape and color, so this does not look for robots. It looks for the floor. In
 * every column of the picture it goes up from the bottom until the gray of the tiles ends. The place where it
 * ends says how far away the thing is, and the place where the thing ends says how tall it is. Tape is flat
 * and balls are low, so anything taller than {@link #MIN_HEIGHT} has to be a robot, or a part of the field,
 * which is known.
 *
 * <p>The camera has to see the floor in front of the robot. Most cameras that are tilted up to read AprilTags close by do not. See
 * {@link #seesFloor}.
 */
public final class FloorScan {
    /** Inches. The largest ball in BIOBUZZ is 3.6. */
    public static final double MIN_HEIGHT = 5.5;

    /** Inches in front of the camera. Further away one pixel is too many inches. */
    public static final double FURTHEST = 85;

    /** Inches from the lens. A robot at 60 in/s needs about so much to see something, and to stop or turn away. */
    private static final double NEAR_ENOUGH = 45;

    private static final double STEP = 1; // columns

    private final int width, height;
    private final CameraMount mount;
    private final double focal;
    /** Where the bottom of each pixel's ray meets the floor, in inches from the camera, or infinite. */
    private final float[] range;
    /** How much each pixel's ray rises in every inch along the floor. */
    private final float[] rise;
    private final float[] dirX, dirY;
    private final double[] point = new double[3];

    // What the floor looks like: brightness, and how far its color is from gray.
    private double light = 95, blueness = 0, redness = 0;
    private boolean learned;

    /** One column's answer: a spot on the floor where something tall begins, in inches from the robot's center. */
    public static final class Edge {
        public final double ahead, left;

        /** The thing goes on below the picture, so it may also begin nearer. */
        final boolean orNearer;

        /** 1 for the first columns on the left of the picture, -1 for the last ones on the right. */
        final int side;

        Edge(double ahead, double left, boolean orNearer, int side) {
            this.ahead = ahead;
            this.left = left;
            this.orNearer = orNearer;
            this.side = side;
        }

        /** Whether this is something that belongs to the field. */
        boolean isIn(RobotWatcher.Field field, double time) {
            for (double share = 1; share > 0; share -= orNearer ? 0.2 : 1) if (field.contains(time, share * ahead, share * left)) return true;
            return false;
        }
    }

    /** @param focalPixels focal length for a picture of this size */
    public FloorScan(int width, int height, CameraMount mount, double focalPixels) {
        this.width = width;
        this.height = height;
        this.mount = mount;
        this.focal = focalPixels;
        range = new float[width * height];
        rise = new float[width * height];
        dirX = new float[width * height];
        dirY = new float[width * height];
        for (int row = 0; row < height; row++) {
            for (int col = 0; col < width; col++) {
                mount.toRobot(1, (width / 2.0 - col - 0.5) / focalPixels, (height / 2.0 - row - 0.5) / focalPixels, point);
                double dx = point[0] - mount.forward, dy = point[1] - mount.left, dz = point[2] - mount.up;
                double flat = Math.hypot(dx, dy);
                int i = row * width + col;
                rise[i] = (float) (dz / flat);
                range[i] = dz < -1e-6 ? (float) (-mount.up / (dz / flat)) : Float.POSITIVE_INFINITY;
                dirX[i] = (float) (dx / flat);
                dirY[i] = (float) (dy / flat);
            }
        }
    }

    /**
     * Learns what the floor looks like. Use it before the match, when there is only floor in front of the robot.
     *
     * @param rgb three bytes for each pixel, row by row from the top
     */
    public void learn(byte[] rgb) {
        List<double[]> floor = new ArrayList<>();
        for (int row = 0; row < height; row++) {
            for (int col = width / 4; col < width * 3 / 4; col += 2) {
                int i = row * width + col;
                if (range[i] < 8 || range[i] > 26) continue;
                floor.add(color(rgb, i));
            }
        }
        if (floor.size() < 20) return;
        double l = middle(floor, 0), b = middle(floor, 1), r = middle(floor, 2);
        // Tiles are gray. If this is not, something else is in the way.
        if (Math.abs(b) > 0.22 || Math.abs(r) > 0.22 || l < 15) return;
        double keep = learned ? 0.8 : 0;
        light = keep * light + (1 - keep) * l;
        blueness = keep * blueness + (1 - keep) * b;
        redness = keep * redness + (1 - keep) * r;
        learned = true;
    }

    /** True once {@link #learn} has seen a floor. */
    public boolean hasLearned() {
        return learned;
    }

    private static double middle(List<double[]> all, int which) {
        double[] v = new double[all.size()];
        for (int i = 0; i < v.length; i++) v[i] = all.get(i)[which];
        java.util.Arrays.sort(v);
        return v[v.length / 2];
    }

    private static double[] color(byte[] rgb, int i) {
        double r = rgb[i * 3] & 255, g = rgb[i * 3 + 1] & 255, b = rgb[i * 3 + 2] & 255;
        double l = 0.3 * r + 0.59 * g + 0.11 * b;
        return new double[] {l, (b - l) / Math.max(20, l), (r - l) / Math.max(20, l)};
    }

    private boolean isFloor(byte[] rgb, int i) {
        double r = rgb[i * 3] & 255, g = rgb[i * 3 + 1] & 255, b = rgb[i * 3 + 2] & 255;
        double l = 0.3 * r + 0.59 * g + 0.11 * b, scale = Math.max(20, l);
        return l > light * 0.55 && l < light * 1.6
                && Math.abs((b - l) / scale - blueness) < 0.22 && Math.abs((r - l) / scale - redness) < 0.22;
    }

    /** Finds where tall things begin, from the right of the picture to the left. */
    public List<Edge> scan(byte[] rgb) {
        List<Edge> edges = new ArrayList<>();
        for (int col = width - 1; col >= 0; col -= STEP) {
            int bottom = -1, gap = 0, top = -1;
            for (int row = height - 1; row >= 0; row--) {
                int i = row * width + col;
                if (bottom < 0 && range[i] > FURTHEST) break;
                if (range[i] < 3) continue;
                if (isFloor(rgb, i)) {
                    if (bottom >= 0 && bottom - top < 1) {
                        bottom = -1; // a single odd pixel
                    } else if (bottom >= 0 && ++gap > 2) {
                        if (tall(bottom, top, col)) break;
                        bottom = -1; // a ball or tape: carry on behind it
                    }
                } else {
                    if (bottom < 0) bottom = row;
                    top = row;
                    gap = 0;
                }
            }
            if (bottom < 0 || !tall(bottom, top, col)) continue;
            int i = bottom * width + col;
            int side = col < 3 ? 1 : col > width - 4 ? -1 : 0;
            edges.add(new Edge(mount.forward + dirX[i] * range[i], mount.left + dirY[i] * range[i], bottom == height - 1, side));
        }
        return edges;
    }

    private boolean tall(int bottom, int top, int col) {
        return mount.up + rise[top * width + col] * range[bottom * width + col] > MIN_HEIGHT;
    }

    /** Puts edges that belong together into one sighting each, and leaves out what is part of the field. */
    public static void group(double time, List<Edge> edges, RobotWatcher.Field field, List<RobotSighting> out) {
        List<Edge> group = new ArrayList<>();
        for (int i = 0; i <= edges.size(); i++) {
            Edge e = i < edges.size() ? edges.get(i) : null;
            if (e != null && e.isIn(field, time)) continue;
            Edge last = group.isEmpty() ? null : group.get(group.size() - 1);
            if (last != null && (e == null || Math.hypot(e.ahead - last.ahead, e.left - last.left) > 7)) {
                add(time, group, out);
                group.clear();
            }
            if (e != null) group.add(e);
        }
    }

    private static void add(double time, List<Edge> group, List<RobotSighting> out) {
        Edge a = group.get(0), b = group.get(group.size() - 1);
        double across = Math.hypot(a.ahead - b.ahead, a.left - b.left);
        if (group.size() < 3 || across < 3.5) return;
        double ahead = 0, left = 0;
        int nearer = 0;
        for (Edge e : group) {
            ahead += e.ahead;
            left += e.left;
            if (e.orNearer) nearer++;
        }
        out.add(new RobotSighting(time, ahead / group.size(), left / group.size(), across, 2 * nearer > group.size(), b.side > 0, a.side < 0));
    }

    /** How far in front of the lens the floor begins to be in the picture, in the middle of it, in inches. Infinite if it never does. */
    public double nearest() {
        return range[(height - 1) * width + width / 2];
    }

    /** True if the camera sees enough of the floor in front of the robot to find others in time. */
    public boolean seesFloor() {
        return nearest() < NEAR_ENOUGH;
    }

    /** False once the camera turned out to sit or point so differently that this would look in the wrong place. */
    public boolean fits(CameraMount now) {
        return Math.abs(now.pitch - mount.pitch) < 0.4 && Math.abs(now.yaw - mount.yaw) < 0.8 && Math.abs(now.roll - mount.roll) < 0.8
                && Math.abs(now.up - mount.up) + Math.abs(now.forward - mount.forward) + Math.abs(now.left - mount.left) < 0.6;
    }

    /** The same camera at its new place. It still knows what the floor looks like. */
    public FloorScan at(CameraMount now) {
        FloorScan next = new FloorScan(width, height, now, focal);
        next.light = light;
        next.blueness = blueness;
        next.redness = redness;
        next.learned = learned;
        return next;
    }

    /** Is this spot on the floor in the picture? Inches from the robot's center. */
    public boolean canSee(double ahead, double left) {
        double[] p = new double[3];
        mount.toCamera(ahead, left, 0, p);
        if (p[0] < 3 || Math.hypot(ahead - mount.forward, left - mount.left) > FURTHEST * 0.8) return false;
        return Math.abs(p[1] / p[0]) * focal < width * 0.45 && Math.abs(p[2] / p[0]) * focal < height * 0.45;
    }
}
