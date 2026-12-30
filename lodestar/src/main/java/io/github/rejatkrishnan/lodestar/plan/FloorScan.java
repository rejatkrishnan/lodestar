package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * Finds things that stand on the floor in a picture.
 *
 * <p>FTC robots come in every shape and color, so this does not look for robots. It looks for the floor, which is gray and smooth, see
 * {@link FloorLook}. In every column of the picture it goes up from the bottom until the floor ends. The place where it ends says how far away
 * the thing is, and the place where the thing ends says how tall it is. Tape is flat and balls are low, so anything taller than
 * {@link #MIN_HEIGHT} has to be a robot, or a part of the field, which is known.
 *
 * <p>The camera has to see the floor in front of the robot. Most cameras that are tilted up to read AprilTags close by do not. See
 * {@link #seesFloor}.
 */
public final class FloorScan {
    /** Inches. The largest ball in BIOBUZZ is 3.6. */
    public static final double MIN_HEIGHT = 5.5;

    /** Through a hole in a robot, one may see floor. It is no higher than so many inches, and no higher than what is below it. */
    private static final double HOLE = 1;

    /** Something low that looks at least so many inches tall may be the rail of a wall. Tape doesn't look like that. */
    private static final double RAIL = 0.7;

    /**
     * A camera that sits high sees the far side of a ball that is right in front of it. That looks taller than the ball is, which is up to so many
     * inches. On a ball, there are dark holes and light spots, and below it is its shadow. None of them looks taller than the second number.
     */
    private static final double BALL = 3.8, SPOT = 0.7;

    /** Inches in front of the camera. Further away one pixel is too many inches. */
    public static final double FURTHEST = 85;

    /** Inches from the lens. A robot at 60 in/s needs about so much to see something, and to stop or turn away. */
    private static final double NEAR_ENOUGH = 45;

    /** Where the edges go away from the lens so many times as far as to the side, that may only be the upper part of a robot. */
    private static final double STEEP = 8;

    /** A seam is no more than so many columns wide in the picture. */
    private static final int SEAM = 2;

    /** It finds a robot when everything of it is in the picture that is further than so many inches from its middle, on one side. */
    private static final double PART = 5;

    final int width, height;
    final CameraMount mount;
    final double focal;
    /** Where the bottom of each pixel's ray meets the floor, in inches from the camera, or infinite. */
    private final float[] range;
    /** How much each pixel's ray rises in every inch along the floor. */
    private final float[] rise;
    private final float[] dirX, dirY;
    private final double[] point = new double[3];

    /** Some pixels that show the floor in front of the camera, unless something stands there. The furthest ones come first. */
    private final int[] near;
    private FloorLook look = new FloorLook();

    /** One column's answer: a spot on the floor where something begins, in inches from the robot's center. */
    public static final class Edge {
        public final double ahead, left;

        /** The thing goes on below the picture, so it may also begin nearer. */
        final boolean orNearer;

        /** It isn't tall. So it may be a ball, or the rail at the bottom of a clear wall. */
        final boolean isLow;

        /** Whether it is a ball, or at least as colorful as one down there. */
        final boolean isBall;

        /**
         * If it is a ball, or if there is a little floor above its lower part, it may only be something low in front of something else. Then this is
         * where that begins, as far as the camera sees it.
         */
        final Edge beyond;

        /** 1 for the first columns on the left of the picture, -1 for the last ones on the right. */
        final int side;

        /** Where it is in the picture, counted from the left, and how many inches from the lens. */
        final int column;
        final double away;
        final CameraMount camera;

        Edge(double ahead, double left, boolean orNearer, boolean isLow, boolean isBall, Edge beyond, int side, int column, double away,
                CameraMount camera) {
            this.ahead = ahead;
            this.left = left;
            this.orNearer = orNearer;
            this.isLow = isLow;
            this.isBall = isBall;
            this.beyond = beyond;
            this.side = side;
            this.column = column;
            this.away = away;
            this.camera = camera;
        }

        /** The same place as a part of something tall that stands beside it. */
        Edge asFoot() {
            return new Edge(ahead, left, orNearer, false, false, null, side, column, away, camera);
        }

        /** The same column if what stands there begins so many inches from the lens. */
        Edge at(double inches) {
            double x = camera.forward + inches / away * (ahead - camera.forward), y = camera.left + inches / away * (left - camera.left);
            return new Edge(x, y, orNearer, isLow, false, null, side, column, inches, camera);
        }

        /** Whether this is a ball in front of something tall that may begin so many inches from the lens. */
        boolean mayHide(double inches) {
            return isBall && beyond != null && inches > away && inches < beyond.away + 1;
        }

        /** Whether it is a good deal further away than another one. */
        boolean isBehind(Edge other) {
            return away - other.away > Math.max(4, 0.15 * other.away);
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

        /** How far to the right in the picture the upper part of something is that stands there, seen from an inch behind it. */
        double leans() {
            return aside(ahead, left, 0) - aside(ahead, left, MIN_HEIGHT);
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

        /** This, or what begins behind it if this is a bar of the field. Null if that is only a ball. */
        Edge withoutBars(RobotWatcher.Field field, double time) {
            Edge e = this;
            while (e.beyond != null && e.isIn(field, time)) e = e.beyond;
            return e.isBall && e.isLow ? null : e;
        }

        /** Whether this may be a part of the field, even one that is further away than it looks. */
        boolean mayBeIn(RobotWatcher.Field field, double time) {
            return isIn(field, time) || field.mayBeWall(time, ahead, left) || field.leansThere(time, camera, ahead, left);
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
        int[] pixels = new int[width * height];
        int n = 0;
        double end = Math.max(40, 2 * nearest());
        for (int row = 0; row < height; row += 2) {
            for (int col = width / 4; col < width * 3 / 4; col += 4) {
                int i = row * width + col;
                if (range[i] >= 8 && range[i] <= end) pixels[n++] = i;
            }
        }
        near = Arrays.copyOf(pixels, n);
    }

    /**
     * Learns what the floor looks like. Before START there is only floor in front of the robot. After that, this only goes with the light.
     *
     * @param rgb three bytes for each pixel, row by row from the top
     * @param rough how far the brightness within each pixel is from its average, times four
     */
    public void learn(byte[] rgb, byte[] rough, boolean started) {
        if (near.length < 20) return;
        // A camera that comes up after START has to do with what it sees then.
        if (started && look.isLearned()) look.follow(rgb, rough, near);
        else look.learn(rgb, rough, near);
    }

    /** True once {@link #learn} has seen a floor. */
    public boolean hasLearned() {
        return look.isLearned();
    }

    /** Where the line of sight through a pixel meets the floor, in inches from the lens. */
    double range(int pixel) {
        return range[pixel];
    }

    /** What the floor looks like to this camera, as far as it knows. */
    FloorLook look() {
        return look;
    }

    /** Which pixels of a picture show the floor. It is asked column by column, from the bottom up. */
    interface Picture {
        default void begin() {}

        boolean isFloor(int pixel);

        /** Whether it is as colorful as a ball. */
        boolean isBall(int pixel);
    }

    /**
     * Finds where tall things begin, from the right of the picture to the left, and after them the low ones that could be rails of the walls. The
     * picture is what {@link #learn} takes.
     */
    public List<Edge> scan(byte[] rgb, byte[] rough) {
        return scan(picture(rgb, rough));
    }

    Picture picture(byte[] rgb, byte[] rough) {
        return new Picture() {
            @Override
            public void begin() {
                look.begin();
            }

            @Override
            public boolean isFloor(int pixel) {
                return look.isFloor(rgb, rough, pixel);
            }

            @Override
            public boolean isBall(int pixel) {
                return look.isBall(rgb, pixel);
            }
        };
    }

    /**
     * Leaves out what only looks tall because balls lie one behind the other. Without them, there is nothing tall in that column.
     *
     * @param balls which pixels show balls
     */
    List<Edge> withoutBalls(List<Edge> edges, Picture picture, boolean[] balls) {
        boolean any = false;
        for (Edge e : edges) any |= e.isBall && !e.isLow;
        if (!any) return edges;
        boolean[] isTall = new boolean[width];
        for (Edge e : scan(new Picture() {
            @Override
            public void begin() {
                picture.begin();
            }

            @Override
            public boolean isFloor(int pixel) {
                return balls[pixel] || picture.isFloor(pixel);
            }

            @Override
            public boolean isBall(int pixel) {
                return picture.isBall(pixel);
            }
        })) isTall[e.column] |= !e.isLow;
        List<Edge> out = new ArrayList<>();
        for (Edge e : edges) if (!e.isBall || e.isLow || isTall[e.column]) out.add(e);
        return out;
    }

    List<Edge> scan(Picture picture) {
        Edge[] found = new Edge[width];
        List<Edge> low = new ArrayList<>(), rails = new ArrayList<>();
        Parts parts = new Parts();
        for (int col = width - 1; col >= 0; col--) {
            int gap = 0;
            boolean begun = false;
            picture.begin();
            for (int row = height - 1; row >= 0; row--) {
                int i = row * width + col;
                if (!begun && range[i] > FURTHEST) break;
                if (range[i] < 3) continue;
                if (picture.isFloor(i)) {
                    if (!begun || parts.mayGoOnBehind(row, ++gap)) continue;
                    parts.end();
                    if (parts.areTall()) break;
                    // A single odd pixel, a ball or tape: carry on behind it
                    if (!parts.beginWithBall()) {
                        if (parts.isMoreThanAPixel()) low.add(parts.edge());
                        if (parts.height() > RAIL) rails.add(parts.edge());
                    }
                    begun = false;
                    continue;
                }
                if (!begun) parts.begin(col, row);
                else if (gap > 0) parts.goOnBehindFloor(row);
                parts.goOn(row, picture.isBall(i));
                begun = true;
                gap = 0;
                if (parts.lastIsTall()) break;
            }
            if (!begun) continue;
            parts.end();
            if (parts.areTall()) found[col] = parts.edge();
        }
        dropSeams(found);
        addFeet(found, low);
        List<Edge> edges = new ArrayList<>();
        for (int col = width - 1; col >= 0; col--) if (found[col] != null) edges.add(found[col]);
        edges.addAll(rails);
        return edges;
    }

    /**
     * Upright things lean outward in the picture of a camera that looks down. So the columns at that end of a robot which is closer to the middle
     * of the picture show its foot, and the floor above that, as if something low stood there. This finds these low things, and puts them beside
     * the robot.
     */
    private void addFeet(Edge[] found, List<Edge> low) {
        for (int side = -1; side <= 1; side += 2) {
            int feet = 0, last = -9; // so many side by side, up to this column
            for (int i = 0; i < low.size(); i++) { // from the right to the left
                Edge e = low.get(side < 0 ? low.size() - 1 - i : i);
                int next = e.column + side;
                if (next < 0 || next >= width || found[next] == null || e.isFarBehind(found[next]) || found[next].isFarBehind(e)) continue;
                feet = last == next ? feet + 1 : 1;
                if (feet > 1 + side * focal * e.leans()) continue;
                found[e.column] = e.asFoot();
                last = e.column;
            }
        }
    }

    /**
     * What stands one behind the other in a column of the picture, from the nearest to the furthest. Such as a ball in front of a wall, or a bar of
     * the field in front of a robot.
     */
    private final class Parts {
        private final int[] begins = new int[height], ends = new int[height];
        private final boolean[] isBall = new boolean[height];
        private int col, n;
        private boolean mayBeSpot; // the last one began right above a ball, so it may only be a spot on that

        /** Something begins in this column. */
        void begin(int col, int row) {
            this.col = col;
            n = 0;
            next(row, false);
        }

        private void next(int row, boolean isAboveBall) {
            begins[n] = ends[n] = row;
            isBall[n++] = false;
            mayBeSpot = isAboveBall;
        }

        /** Whether the floor in this row, the last one of so many, may only be a hole, so that it goes on above that. */
        boolean mayGoOnBehind(int row, int gap) {
            if (!isMoreThanAPixel()) return false;
            double height = height();
            return gap <= 2 || looks(row, begins[0], col) - height <= Math.min(height, HOLE);
        }

        /** The next one begins, because there is floor below it. */
        void goOnBehindFloor(int row) {
            end();
            next(row, false);
        }

        void end() {
            if (mayBeSpot && isSpot(ends[n - 1])) n--; // that was only the rim of the ball
            mayBeSpot = false;
        }

        /** One more pixel of the same thing, unless its color says that this is another one. */
        void goOn(int row, boolean isColorful) {
            if (!isColorful && isBall[n - 1]) {
                next(row, true);
            } else if (isColorful && !isBall[n - 1] && isSpot(row)) {
                if (mayBeSpot) n--;
                else isBall[n - 1] = true; // what is below was its shadow
                mayBeSpot = false;
                if (n > 1 && isBall[n - 2] && looks(ends[n - 2], begins[n - 2], col) < ball(range[begins[n - 2] * width + col])) {
                    // Of balls that lie one behind the other, only the last one counts.
                    n--;
                    begins[n - 1] = begins[n];
                }
            }
            ends[n - 1] = row;
        }

        /** Whether the last one is so small up to there that it may only be a spot. */
        private boolean isSpot(int top) {
            int from = begins[n - 1];
            return from - top <= 3 || looks(top, begins[0], col) - looks(from, begins[0], col) < SPOT;
        }

        boolean isMoreThanAPixel() {
            return begins[0] > ends[n - 1];
        }

        /** How tall all of them together look. */
        double height() {
            return looks(ends[n - 1], begins[0], col);
        }

        /** Whether that is so tall that they can't all be low. */
        boolean areTall() {
            return isTall(0);
        }

        private boolean isTall(int k) {
            return looks(ends[n - 1], begins[k], col) >= tall(range[begins[k] * width + col]);
        }

        /** Whether the last one is so tall that nobody needs to know what is behind it. */
        boolean lastIsTall() {
            return !mayBeSpot && isTall(n - 1);
        }

        boolean beginWithBall() {
            return isBall[0];
        }

        /** The first one. */
        Edge edge() {
            Edge next = null;
            for (int k = n - 1; k >= 0; k--) next = FloorScan.this.edge(begins[k], col, !isTall(k), isBall[k], next);
            return next;
        }
    }

    private Edge edge(int row, int col, boolean isLow, boolean isBall, Edge beyond) {
        int i = row * width + col, side = col < 3 ? 1 : col > width - 4 ? -1 : 0;
        double ahead = mount.forward + dirX[i] * range[i], left = mount.left + dirY[i] * range[i];
        return new Edge(ahead, left, row == height - 1, isLow, isBall, beyond, side, col, range[i], mount);
    }

    /**
     * What {@link #scan(byte[], byte[])} would find in a picture of these things, if this robot was there. A robot on wheels is several of them,
     * because the camera sees some of the floor under it. The simulator asks this.
     *
     * @param real where the camera really is, which this may have slightly wrong
     */
    public List<Edge> scan(List<Solid> things, Pose robot, FloorScan real) {
        return scan(real.picture(things, robot));
    }

    /** What one would see from here in a picture of these things, if this robot was there. */
    Scene picture(List<Solid> things, Pose robot) {
        return new Scene(things, robot);
    }

    /** What a simulated camera sees. It works out only the pixels that somebody asks for. */
    final class Scene implements Picture {
        private final List<List<Thing>> columns = new ArrayList<>(); // what may be in each column of the picture, the nearest things first
        private final Thing[] seen = new Thing[width * height];
        private final boolean[] known = new boolean[width * height];

        private Scene(List<Solid> things, Pose robot) {
            for (int i = 0; i < width; i++) columns.add(new ArrayList<>());
            double[] point = new double[3];
            List<Thing> all = new ArrayList<>();
            for (Solid s : things) all.add(new Thing(s, robot, FloorScan.this, point));
            Collections.sort(all, (a, b) -> Double.compare(a.nearest, b.nearest));
            for (Thing t : all) {
                for (int col = (int) Math.ceil(Math.max(0, t.first)); col <= Math.min(width - 1, t.last); col++) columns.get(col).add(t);
            }
        }

        @Override
        public boolean isFloor(int pixel) {
            return nearest(pixel) == null;
        }

        @Override
        public boolean isBall(int pixel) {
            Thing its = nearest(pixel);
            return its != null && its.its.isBall;
        }

        /** What a pixel shows, or null for the floor. */
        private Thing nearest(int pixel) {
            if (known[pixel]) return seen[pixel];
            int row = pixel / width;
            Thing best = null;
            double least = Double.POSITIVE_INFINITY;
            for (Thing t : columns.get(pixel % width)) {
                if (t.nearest > range[pixel] || t.nearest > least) break;
                if (row < t.top || row > t.bottom) continue;
                double away = t.from(dirX[pixel], dirY[pixel], rise[pixel]);
                if (!(away < least)) continue;
                best = t;
                least = away;
            }
            known[pixel] = true;
            return seen[pixel] = best;
        }

        /** Which pixels show balls of which kinds: for each one the number of the kind, or -1. A ball has the name of its kind. */
        int[] balls(List<BallKind> kinds) {
            int[] out = new int[width * height];
            Arrays.fill(out, -1);
            for (int col = 0; col < width; col++) {
                for (Thing t : columns.get(col)) {
                    int kind = -1;
                    for (int k = 0; k < kinds.size() && t.its.isBall; k++) if (kinds.get(k).name.equals(t.its.name)) kind = k;
                    if (kind < 0 || t.nearest > BallScan.FURTHEST * 1.2) continue;
                    for (int row = (int) Math.ceil(Math.max(0, t.top)); row <= Math.min(height - 1, t.bottom); row++) {
                        if (nearest(row * width + col) == t) out[row * width + col] = kind;
                    }
                }
            }
            return out;
        }
    }

    /**
     * Something solid as a lens sees it. If it leans, this sets it upright, and makes all lines of sight lean the other way instead.
     */
    private static final class Thing {
        private final Solid its;
        private final double c, s, leansAhead, leansLeft;
        private final double middleX, middleY; // from the lens to its middle
        private final double x, y; // the same along its length and its width
        private final double lower, upper; // its ends, from the height of the lens
        final double nearest; // the floor nearer than so many inches is in front of it
        double first = Double.POSITIVE_INFINITY, last = Double.NEGATIVE_INFINITY; // it is only between these columns
        double top = Double.POSITIVE_INFINITY, bottom = Double.NEGATIVE_INFINITY; // and between these rows

        Thing(Solid its, Pose robot, FloorScan camera, double[] point) {
            this.its = its;
            CameraMount lens = camera.mount;
            Pose seen = new Pose(its.x, its.y, its.heading).relativeTo(robot);
            Pose leans = new Pose(its.leansX, its.leansY, 0).relativeTo(new Pose(0, 0, robot.heading));
            leansAhead = leans.x;
            leansLeft = leans.y;
            c = Math.cos(seen.heading);
            s = Math.sin(seen.heading);
            double ahead = seen.x - lens.forward + leansAhead * lens.up, left = seen.y - lens.left + leansLeft * lens.up;
            middleX = ahead;
            middleY = left;
            x = ahead * c + left * s;
            y = left * c - ahead * s;
            lower = its.from - lens.up;
            upper = its.to - lens.up;
            double highest = Math.min(its.to, lens.up + 2 * MIN_HEIGHT); // nobody looks at what is above that
            nearest = its.leans() ? 0 : Math.hypot(Math.max(0, Math.abs(x) - its.halfLength), Math.max(0, Math.abs(y) - its.halfWidth));
            int behind = 0; // so many of its corners are behind the camera
            for (int i = 0; i < 8; i++) {
                double along = (i & 1) == 0 ? its.halfLength : -its.halfLength, across = (i & 2) == 0 ? its.halfWidth : -its.halfWidth;
                double up = i < 4 ? its.from : highest;
                lens.toCamera(seen.x + along * c - across * s + leansAhead * up, seen.y + along * s + across * c + leansLeft * up, up, point);
                if (point[0] < 1) {
                    behind++;
                    continue;
                }
                double col = camera.width / 2.0 - 0.5 - camera.focal * point[1] / point[0];
                double row = camera.height / 2.0 - 0.5 - camera.focal * point[2] / point[0];
                first = Math.min(first, col - 1);
                last = Math.max(last, col + 1);
                top = Math.min(top, row - 1);
                bottom = Math.max(bottom, row + 1);
            }
            if (behind > 0 && behind < 8) { // it goes on behind the camera
                first = top = Double.NEGATIVE_INFINITY;
                last = bottom = Double.POSITIVE_INFINITY;
            }
            if (highest < its.to) top = Double.NEGATIVE_INFINITY;
        }

        /** How many inches of floor are in front of it in this direction, or infinite. The line of sight rises so much in every inch. */
        double from(double ux, double uy, double rises) {
            if (its.isBall) {
                double up = (lower + upper) / 2, along = (middleX * ux + middleY * uy + up * rises) / (1 + rises * rises);
                double off = middleX * middleX + middleY * middleY + up * up - along * along * (1 + rises * rises);
                return along > 0 && off < its.halfLength * its.halfLength ? along : Double.POSITIVE_INFINITY;
            }
            double ax = ux - leansAhead * rises, ay = uy - leansLeft * rises, alongX = ax * c + ay * s, alongY = ay * c - ax * s;
            // From where to where the line is between two opposite sides of it, between the other two, and between its lower and its upper end
            double x0 = (x - its.halfLength) / alongX, x1 = (x + its.halfLength) / alongX;
            double y0 = (y - its.halfWidth) / alongY, y1 = (y + its.halfWidth) / alongY, z0 = lower / rises, z1 = upper / rises;
            double in = Math.max(Math.max(Math.min(x0, x1), Math.min(y0, y1)), Math.min(z0, z1));
            return in > 0 && in < Math.min(Math.min(Math.max(x0, x1), Math.max(y0, y1)), Math.max(z0, z1)) ? in : Double.POSITIVE_INFINITY;
        }
    }

    /** How tall something looks that stands between these two rows. */
    private double looks(int top, int bottom, int col) {
        return mount.up + rise[top * width + col] * range[bottom * width + col];
    }

    /** How tall something has to look that begins so many inches from the lens, so that it can't be a ball. */
    private double tall(double inches) {
        return Math.max(MIN_HEIGHT, ball(inches));
    }

    /** How tall the largest ball looks that begins so many inches from the lens. */
    private double ball(double inches) {
        return mount.up - inches * (mount.up - BALL) / (inches + BALL);
    }

    /** A seam between two tiles, or the edge of some tape, that runs straight away from the camera looks like something tall. But it is very thin. */
    private static void dropSeams(Edge[] found) {
        for (int first = 0, next; first < found.length; first = next) {
            next = first + 1;
            if (found[first] == null) continue;
            while (next < found.length && found[next] != null && !found[next].isBehind(found[next - 1])
                    && !found[next - 1].isBehind(found[next])) next++;
            if (next - first > SEAM || first == 0 || next == found.length) continue;
            boolean left = found[first - 1] == null || found[first - 1].isBehind(found[first]);
            boolean right = found[next] == null || found[next].isBehind(found[next - 1]);
            if (left && right) for (int i = first; i < next; i++) found[i] = null;
        }
    }

    /** Puts edges that belong together into one sighting each, and leaves out what is part of the field. */
    public static void group(double time, List<Edge> edges, RobotWatcher.Field field, List<RobotSighting> out) {
        new EdgeGroups(time, edges, field, out).find();
    }

    /** How far in front of the lens the floor begins to be in the picture, in the middle of it, in inches. Infinite if it never does. */
    public double nearest() {
        return range[(height - 1) * width + width / 2];
    }

    /** True if the camera sees enough of the floor in front of the robot to find others in time. */
    public boolean seesFloor() {
        return nearest() < NEAR_ENOUGH;
    }

    /** How far up in the picture the floor is that is as far away as this looks, so far to the left in it. */
    double furthest(double aside) {
        double[] p = new double[3];
        double up = 0;
        for (int i = 0; i < 2; i++) {
            mount.toRobot(1, aside, up, p);
            double ahead = p[0] - mount.forward, left = p[1] - mount.left, share = FURTHEST / Math.hypot(ahead, left);
            mount.toCamera(mount.forward + share * ahead, mount.left + share * left, 0, p);
            up = p[2] / p[0];
        }
        return up;
    }

    /** False once the camera turned out to sit or point so differently that this would look in the wrong place. */
    public boolean fits(CameraMount now) {
        return Math.abs(now.pitch - mount.pitch) < 0.15 && Math.abs(now.yaw - mount.yaw) < 0.8 && Math.abs(now.roll - mount.roll) < 0.3
                && Math.abs(now.up - mount.up) + Math.abs(now.forward - mount.forward) + Math.abs(now.left - mount.left) < 0.6;
    }

    /** The same camera at its new place. It still knows what the floor looks like. */
    public FloorScan at(CameraMount now) {
        FloorScan next = new FloorScan(width, height, now, focal);
        next.look = look;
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
