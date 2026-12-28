package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Angles;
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

    /** Columns that are no further apart are side by side. Something nearer by so many inches hides what is behind it. */
    private static final int BESIDE = 2;
    private static final double IN_FRONT = 4;

    /**
     * Two things with more inches of floor between them are two robots. The second number is enough if both of them go on where the camera doesn't
     * see them, because one robot can't be that wide.
     */
    private static final double GAP = 7, LITTLE_GAP = 3;

    /** A robot is wider than so many inches, and seldom wider than the second number. What is wider than the last one is two robots side by side. */
    private static final double NARROWEST = 3.5, WIDEST = 20, TWO = 28;

    /**
     * Between the wheels of a robot, the camera sees some of the floor under it. So there it looks further away, by up to this share of the distance.
     * And by less than the second number unless its front is open.
     */
    private static final double OPEN = 0.35, UNDER = 0.25;

    /** Floor between two parts of something tells so many times as much as a jump of as many inches in how far away they are. */
    private static final double BETWEEN = 3;

    /** Where the edges go away from the lens so many times as far as to the side, that may only be the upper part of a robot. */
    private static final double STEEP = 8;

    /** It finds a robot when everything of it is in the picture that is further than so many inches from its middle, on one side. */
    private static final double PART = 5;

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

        /** Where it is in the picture, counted from the left, and how many inches from the lens. */
        final int column;
        final double away;
        final CameraMount camera;

        Edge(double ahead, double left, boolean orNearer, int side, int column, double away, CameraMount camera) {
            this.ahead = ahead;
            this.left = left;
            this.orNearer = orNearer;
            this.side = side;
            this.column = column;
            this.away = away;
            this.camera = camera;
        }

        /** Whether it is so much further away than the next one that this is hardly the side of a robot. */
        boolean isFarBehind(Edge next) {
            return away - next.away > STEEP * beside(next);
        }

        /**
         * Whether this is the upper part of something upright that stands at another edge. Upright things lean outward in the picture of a camera
         * that looks down. So a few columns beside a robot show floor first and then the upper part of the robot, as if that stood far behind it.
         * They do so far out as it leans at the height where this line of sight passes, give or take a column.
         */
        boolean isAbove(Edge foot) {
            double below = aside(foot.ahead, foot.left, 0), leans = aside(foot.ahead, foot.left, camera.up * (1 - foot.away / away)) - below;
            return leans / (aside(ahead, left, 0) - below) > 1 - 1.0 / Math.abs(column - foot.column);
        }

        /** How far to the left something is in the picture. */
        private double aside(double ahead, double left, double up) {
            double[] p = new double[3];
            camera.toCamera(ahead, left, up, p);
            return p[1] / p[0];
        }

        /** How many inches this is beside another one, as the camera sees it. */
        double beside(Edge other) {
            double x = other.ahead - camera.forward, y = other.left - camera.left;
            return Math.abs((ahead - other.ahead) * y - (left - other.left) * x) / Math.max(1, other.away);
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
            if (bottom >= 0 && tall(bottom, top, col)) edges.add(edge(bottom, col));
        }
        return edges;
    }

    private Edge edge(int row, int col) {
        int i = row * width + col, side = col < 3 ? 1 : col > width - 4 ? -1 : 0;
        return new Edge(mount.forward + dirX[i] * range[i], mount.left + dirY[i] * range[i], row == height - 1, side, col, range[i], mount);
    }

    /**
     * What {@link #scan(byte[])} would find in a picture of boxes. Each is given as inches ahead of this robot's center to its middle, to the left,
     * half its length and half its width, how far it is turned to the left, in radians, and how many inches it is above the floor. Such as the frame
     * of a robot on wheels: the camera sees some of the floor under it. The simulator asks this.
     *
     * @param real where the camera really is, which this may have slightly wrong
     */
    public List<Edge> scan(List<double[]> things, FloorScan real) {
        List<Edge> edges = new ArrayList<>();
        double[][] boxes = new double[things.size()][];
        for (int i = 0; i < boxes.length; i++) boxes[i] = real.fromLens(things.get(i));
        for (int col = width - 1; col >= 0; col -= STEP) {
            for (int row = height - 1; row >= 0; row--) {
                int i = row * width + col;
                if (real.range[i] > FURTHEST) break;
                if (real.range[i] < 3 || !real.isHidden(i, boxes)) continue;
                if (range[i] <= FURTHEST) edges.add(edge(row, col));
                break;
            }
        }
        return edges;
    }

    /**
     * A box as the lens sees it: where its middle is, along its length and along its width, which way it is turned, half its length and width, how
     * much further away the floor under it ends, and how many inches away the closest place of it is.
     */
    private double[] fromLens(double[] t) {
        double dx = t[0] - mount.forward, dy = t[1] - mount.left, c = Math.cos(t[4]), s = Math.sin(t[4]), x = dx * c + dy * s, y = dy * c - dx * s;
        double further = mount.up / (mount.up - t[5]);
        double closest = Math.hypot(Math.max(0, Math.abs(x) - t[2]), Math.max(0, Math.abs(y) - t[3]));
        return new double[] {x, y, c, s, t[2], t[3], further, closest * further};
    }

    /** Whether one of these boxes hides the floor at a pixel. */
    private boolean isHidden(int pixel, double[][] boxes) {
        double ux = dirX[pixel], uy = dirY[pixel], far = range[pixel];
        for (double[] b : boxes) {
            if (b[7] > far) continue;
            // From where to where the line of sight is between two opposite sides of it, and between the other two
            double alongX = ux * b[2] + uy * b[3], alongY = uy * b[2] - ux * b[3];
            double x0 = (b[0] - b[4]) / alongX, x1 = (b[0] + b[4]) / alongX, y0 = (b[1] - b[5]) / alongY, y1 = (b[1] + b[5]) / alongY;
            double in = Math.max(Math.min(x0, x1), Math.min(y0, y1)), out = Math.min(Math.max(x0, x1), Math.max(y0, y1));
            if (in > 0 && in < out && in * b[6] <= far) return true;
        }
        return false;
    }

    private boolean tall(int bottom, int top, int col) {
        return mount.up + rise[top * width + col] * range[bottom * width + col] > MIN_HEIGHT;
    }

    /** Puts edges that belong together into one sighting each, and leaves out what is part of the field. */
    public static void group(double time, List<Edge> edges, RobotWatcher.Field field, List<RobotSighting> out) {
        int[] its = new int[edges.size()]; // the edges of one group
        boolean[] above = new boolean[edges.size()];
        for (int i = 0; i < above.length; i++) above[i] = isAbove(edges, i, -1) || isAbove(edges, i, 1);
        int n = 0;
        for (int i = 0; i < edges.size(); i++) {
            Edge e = edges.get(i);
            if (above[i] || e.isIn(field, time)) continue;
            if (n > 0 && isAnother(edges, its[n - 1], i)) {
                add(time, edges, above, its, 0, n, out);
                n = 0;
            }
            its[n++] = i;
        }
        add(time, edges, above, its, 0, n, out);
    }

    /** Whether an edge is only the upper part of something that stands beside it in the picture, on that side. */
    private static boolean isAbove(List<Edge> edges, int i, int side) {
        Edge e = edges.get(i), beyond = next(edges, i, -side);
        // If it goes on at about the same distance on the other side, it is something that stands behind.
        if (beyond != null && !beyond.isFarBehind(e)) return false;
        for (int k = i; ; k += side) {
            Edge foot = next(edges, k, side);
            if (foot == null || !edges.get(k).isFarBehind(foot)) return false;
            if (e.isAbove(foot)) return true;
        }
    }

    /** The edge right beside another one in the picture, or null if there is only floor. */
    private static Edge next(List<Edge> edges, int i, int step) {
        if (i + step < 0 || i + step >= edges.size()) return null;
        Edge next = edges.get(i + step);
        return Math.abs(next.column - edges.get(i).column) <= BESIDE ? next : null;
    }

    /** Whether something that is nearer hides where this goes on. */
    private static boolean isHidden(List<Edge> edges, boolean[] above, int i, int step) {
        Edge next = next(edges, i, step);
        return next != null && next.away < edges.get(i).away - (above[i + step] ? 0 : IN_FRONT);
    }

    /** Whether two edges belong to two different things. Those between them are part of the field. */
    private static boolean isAnother(List<Edge> edges, int a, int b) {
        double one = edges.get(a).away, other = edges.get(b).away;
        return floorBetween(edges, a, b) > GAP || Math.abs(one - other) > OPEN * Math.min(one, other);
    }

    /** How many inches of floor the camera sees between two edges. What something nearer hides, such as a leg of a HIVE's frame, doesn't count. */
    private static double floorBetween(List<Edge> edges, int a, int b) {
        Edge right = edges.get(a), left = edges.get(b);
        double hidden = 0, nearest = Math.min(right.away, left.away);
        for (int i = a + 1; i < b; i++) if (edges.get(i).away < nearest) hidden++;
        return left.beside(right) * (1 - hidden / (right.column - left.column));
    }

    private static double across(Edge a, Edge b) {
        return Math.hypot(a.ahead - b.ahead, a.left - b.left);
    }

    /**
     * Adds the edges from {@code from} on until before {@code to}, which are one thing. If that is too wide, they are two: one behind the other, or
     * side by side.
     */
    private static void add(double time, List<Edge> edges, boolean[] above, int[] its, int from, int to, List<RobotSighting> out) {
        int n = to - from, nearer = 0, behind = -1;
        if (n < 3) return;
        Edge right = edges.get(its[from]), left = edges.get(its[to - 1]);
        double across = across(right, left), sumAhead = 0, sumLeft = 0, sumAway = 0, jump = 0, gap = 0;
        if (across < NARROWEST) return;
        NearSide side = new NearSide(n, right.camera.forward, right.camera.left);
        for (int i = from; i < to; i++) {
            Edge e = edges.get(its[i]);
            side.add(e.ahead, e.left, e.orNearer);
            sumAhead += e.ahead;
            sumLeft += e.left;
            sumAway += e.away;
            if (e.orNearer) nearer++;
            if (i == from) continue;
            double floor = floorBetween(edges, its[i - 1], its[i]), here = Math.max(Math.abs(e.away - edges.get(its[i - 1]).away), BETWEEN * floor);
            if (here <= jump) continue;
            jump = here;
            gap = floor;
            behind = i;
        }
        boolean onLeft = left.side > 0 || isHidden(edges, above, its[to - 1], 1), onRight = right.side < 0 || isHidden(edges, above, its[from], -1);
        boolean jumps = jump > UNDER * sumAway / n;
        if (across > (jumps ? WIDEST : TWO) || onLeft && onRight && gap > LITTLE_GAP) {
            if (!jumps && jump < IN_FRONT) behind = from + n / 2;
            add(time, edges, above, its, from, behind, out);
            add(time, edges, above, its, behind, to, out);
            return;
        }
        out.add(new RobotSighting(
                time, sumAhead / n, sumLeft / n, across, 2 * nearer > n, onLeft, onRight, side, right.camera.forward, right.camera.left));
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

    /**
     * Would it find a robot whose middle is at this place, in inches from this robot's center? It is enough when a part of it is in the picture.
     * Its lower end may be below that.
     */
    public boolean notices(double ahead, double left) {
        double dx = ahead - mount.forward, dy = left - mount.left, away = Math.sqrt(dx * dx + dy * dy);
        if (away > FURTHEST * 0.8) return false;
        double beside = Math.abs(Angles.wrap(Math.atan2(dy, dx) - Math.toRadians(mount.yaw)));
        return beside - (away > PART ? Math.asin(PART / away) : Math.PI / 2) < Math.atan(width * 0.45 / focal);
    }

    /** Is this spot on the floor in the picture? Inches from the robot's center. */
    public boolean canSee(double ahead, double left) {
        double[] p = new double[3];
        mount.toCamera(ahead, left, 0, p);
        if (p[0] < 3 || Math.hypot(ahead - mount.forward, left - mount.left) > FURTHEST * 0.8) return false;
        return Math.abs(p[1] / p[0]) * focal < width * 0.45 && Math.abs(p[2] / p[0]) * focal < height * 0.45;
    }
}
