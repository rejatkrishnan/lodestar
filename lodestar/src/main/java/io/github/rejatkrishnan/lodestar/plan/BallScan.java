package io.github.rejatkrishnan.lodestar.plan;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * Finds the balls of a game in a picture. A ball on the floor has the right color, it is round, and it is as large as a ball has to be at that place
 * of the picture. That tells it from tape, from colorful parts of a robot, and from balls that somebody holds.
 */
final class BallScan {
    /** Inches from the lens. Further away, a ball is only a few pixels wide. */
    static final double FURTHEST = 75;

    /** Pixels from its middle to its side, at least. */
    private static final double SMALLEST = 1.6;

    /**
     * At least the first share of a ball has its color. The rest may be holes, or shine. Around it, at most the second share does, because it may
     * have neighbors. That counts against it, but only so much. Then this has to be left.
     */
    private static final double FILLED = 0.6, AROUND = 0.6, AGAINST = 0.5, ENOUGH = 0.55;

    /**
     * How round something is shows from so many pixels on. Then so much of each side has its color, and so much of all four sides together. What is
     * longer than wide by so many times, squared, is a line of tape.
     */
    private static final double SHOWS = 2.5, SIDE = 0.2, SIDES = 0.5, LONGER = 2.5;

    /** If so much of the picture has the same color from two to four times as high as its middle, this is the lower end of something tall. */
    private static final double TALL = 0.5;

    /** If something tall begins in front of it, and hides so many inches of what stands there, this is a part of that. */
    private static final double HIDES = 0.6;

    /** With its rim, a ball is so many times as large. */
    private static final double RIM = 1.15;

    /** Two whose middles are this close together, in radii of the smaller one, may be one ball. */
    private static final double TOGETHER = 1.4;

    /** Which kind of ball has the color of a pixel. */
    interface Colors {
        /** Its number in the list, or -1. */
        int kind(int pixel);
    }

    private static final class Found {
        final BallKind kind;
        final double row, column, radius, score;

        Found(BallKind kind, double row, double column, double radius, double score) {
            this.kind = kind;
            this.row = row;
            this.column = column;
            this.radius = radius;
            this.score = score;
        }
    }

    private final FloorScan view;
    private final List<BallKind> kinds;
    private final double[][] colors;
    private final int width, height;

    /** How many pixels an inch is long on the floor there, or 0 where no ball is looked for. */
    private final float[] perInch;

    private final int[] kindOf;
    private int kind; // it looks for this one now

    /** So many pixels of that kind are above and to the left. */
    private final int[] sums;
    private int inside, pixels; // so many of so many

    // What the last picture has shown
    private double[] begins; // how many inches from the lens something tall begins in each column, or infinite
    private boolean[] covers; // which pixels show balls

    BallScan(FloorScan view, List<BallKind> kinds) {
        this.view = view;
        this.kinds = kinds;
        colors = new double[kinds.size()][];
        for (int k = 0; k < colors.length; k++) colors[k] = FloorLook.direction(kinds.get(k).color);
        width = view.width;
        height = view.height;
        perInch = new float[width * height];
        kindOf = new int[width * height];
        sums = new int[(width + 1) * (height + 1)];
        double up = view.mount.up;
        for (int i = 0; i < perInch.length; i++) {
            double range = view.range(i);
            if (range > FURTHEST * 1.2) continue;
            double x = (width / 2.0 - i % width - 0.5) / view.focal, y = (height / 2.0 - i / width - 0.5) / view.focal;
            double n = Math.sqrt(1 + x * x + y * y);
            // Beside the middle of a picture, everything is a little larger.
            perInch[i] = (float) (view.focal * n * (1 + n) / 2 / Math.sqrt(range * range + up * up));
        }
    }

    /** Whether it looks for these, with a camera that sits like this. */
    boolean isFor(FloorScan now, List<BallKind> wanted) {
        return view == now && kinds == wanted;
    }

    /**
     * Looks for balls in a picture.
     *
     * @param rgb three bytes for each pixel, row by row from the top
     * @param edges what {@link FloorScan#scan} has found in the same picture
     */
    BallPicture find(double time, byte[] rgb, List<FloorScan.Edge> edges) {
        FloorLook look = view.look();
        return find(time, pixel -> look.color(rgb, pixel, colors), edges);
    }

    /** The same, if somebody knows already which kind of ball has the color of each pixel. */
    BallPicture find(double time, Colors colors, List<FloorScan.Edge> edges) {
        begins = new double[width];
        Arrays.fill(begins, Double.POSITIVE_INFINITY);
        for (FloorScan.Edge e : edges) {
            while (e != null && (e.isLow || e.isBall)) e = e.beyond;
            if (e != null) begins[e.column] = Math.min(begins[e.column], e.away);
        }
        covers = new boolean[width * height];
        List<BallSighting> out = new ArrayList<>();
        for (Found f : circles(colors)) {
            BallSighting its = place(f);
            if (its.away > FURTHEST || isPartOfSomething(f, its.away)) continue;
            out.add(its);
            covers(f);
        }
        return new BallPicture(time, out, view, begins);
    }

    /** Which pixels of that picture show the balls that it has found. */
    boolean[] covers() {
        return covers;
    }

    private void covers(Found f) {
        double radius = RIM * f.radius + 0.5;
        for (int row = (int) Math.max(0, f.row - radius); row <= Math.min(height - 1, f.row + radius); row++) {
            for (int col = (int) Math.max(0, f.column - radius); col <= Math.min(width - 1, f.column + radius); col++) {
                double dx = col - f.column, dy = row - f.row;
                if (dx * dx + dy * dy < radius * radius) covers[row * width + col] = true;
            }
        }
    }

    /** Everything that is as round and as large as a ball. */
    private List<Found> circles(Colors colors) {
        int[] count = new int[kinds.size()];
        for (int i = 0; i < kindOf.length; i++) {
            int k = kindOf[i] = colors.kind(i);
            if (k >= 0) count[k]++;
        }
        List<Found> all = new ArrayList<>();
        for (int k = 0; k < count.length; k++) if (count[k] > 4) look(k, all);
        return all;
    }

    /** Looks for balls of one kind. */
    private void look(int k, List<Found> all) {
        kind = k;
        sum();
        BallKind its = kinds.get(k);
        double half = its.thick / 2, up = view.mount.up;
        if (up < half + 1) return;
        double nearer = up / (up - half); // its middle is above the floor, so it is nearer than the floor behind it
        List<Found> found = new ArrayList<>();
        for (int row = 0; row < height; row++) {
            for (int col = 0; col < width; col++) {
                double radius = perInch[row * width + col] * half * nearer;
                if (radius < SMALLEST || radius > 8 && (row + col & 1) == 1) continue;
                int part = (int) Math.round(0.7 * radius);
                if (box(row - part, col - part, row + part + 1, col + part + 1) < FILLED * 0.8 * (2 * part + 1) * (2 * part + 1)) continue;
                double score = score(row, col, radius);
                if (score > ENOUGH) found.add(new Found(its, row, col, radius, score));
            }
        }
        found.sort((a, b) -> Double.compare(b.score, a.score));
        List<Found> balls = new ArrayList<>();
        for (Found f : found) if (isAlone(f, balls) && isBall((int) f.row, (int) f.column, f.radius)) balls.add(f);
        for (Found f : balls) all.add(exactly(f));
    }

    /** Whether none of the others may be the same ball. */
    private static boolean isAlone(Found f, List<Found> others) {
        for (Found other : others) {
            if (Math.hypot(f.row - other.row, f.column - other.column) <= TOGETHER * Math.min(f.radius, other.radius)) return false;
        }
        return true;
    }

    /**
     * The same ball, but with its middle between the pixels, and not on one of them. Far away, a pixel is several inches of the floor, so it would be
     * off by as much. This takes the middle of everything there that has its color. What an edge of the picture cuts off on one side doesn't count on
     * the other side either.
     */
    private Found exactly(Found f) {
        int row = (int) f.row, column = (int) f.column, n = 0, rows = 0, columns = 0;
        double radius = RIM * f.radius + 0.5;
        int high = Math.min((int) radius, Math.min(row, height - 1 - row)), wide = Math.min(column, width - 1 - column);
        for (int dy = -high; dy <= high; dy++) {
            int half = Math.min(wide, (int) Math.sqrt(radius * radius - dy * dy));
            for (int dx = -half; dx <= half; dx++) {
                if (kindOf[(row + dy) * width + column + dx] != kind) continue;
                n++;
                rows += dy;
                columns += dx;
            }
        }
        return n == 0 ? f : new Found(f.kind, row + (double) rows / n, column + (double) columns / n, f.radius, f.score);
    }

    /** How much it looks like there is one here, from 0 to 1. */
    private double score(int row, int col, double radius) {
        disc(row, col, 0.9 * radius);
        if (pixels < 0.6 * Math.PI * 0.81 * radius * radius) return 0; // too much of it is outside of the picture
        double in = (double) inside / pixels;
        if (in < FILLED) return 0;
        disc(row, col, RIM * radius);
        int in0 = inside, all0 = pixels;
        disc(row, col, 1.5 * radius);
        double out = (double) (inside - in0) / Math.max(1, pixels - all0);
        return out > AROUND ? 0 : in - AGAINST * out;
    }

    /** Whether something as large as a ball looks like one, too. */
    private boolean isBall(int row, int col, double radius) {
        int above = row - (int) Math.round(3 * radius);
        if (above > 0 && part(above, col, (int) Math.round(1.1 * radius), (int) Math.round(0.7 * radius)) > TALL) return false;
        if (radius < SHOWS) return true;
        int side = (int) Math.round(0.7 * radius), half = (int) Math.round(0.35 * radius), thin = (int) Math.round(0.2 * radius);
        double left = part(row, col - side, half, thin), right = part(row, col + side, half, thin);
        double upper = part(row - side, col, thin, half), lower = part(row + side, col, thin, half);
        if (Math.min(Math.min(left, right), Math.min(upper, lower)) < SIDE || left + right + upper + lower < 4 * SIDES) return false;
        // On the floor, one sees some of that beside it on the left or on the right.
        int corner = (int) Math.round(0.95 * radius), size = (int) Math.round(0.15 * radius);
        if (part(row + corner, col - corner, size, size) >= 0.5 && part(row + corner, col + corner, size, size) >= 0.5) return false;
        return longer(row, col, 1.3 * radius) < LONGER;
    }

    /** Which share of the pixels around this one is of this kind, so many up and down, and so many to both sides. Nobody knows what is outside. */
    private double part(int row, int col, int down, int aside) {
        int top = Math.max(0, row - down), bottom = Math.min(height, row + down + 1);
        int from = Math.max(0, col - aside), to = Math.min(width, col + aside + 1);
        return top >= bottom || from >= to ? 0.5 : (double) box(top, from, bottom, to) / ((bottom - top) * (to - from));
    }

    /** How many times as long as wide everything of this kind is in a circle, squared. */
    private double longer(int row, int col, double radius) {
        int far = (int) radius, n = 0;
        double x = 0, y = 0, xx = 0, xy = 0, yy = 0;
        for (int dy = Math.max(-far, -row); dy <= far && row + dy < height; dy++) {
            int half = (int) Math.sqrt(radius * radius - dy * dy);
            for (int dx = Math.max(-half, -col); dx <= half && col + dx < width; dx++) {
                if (kindOf[(row + dy) * width + col + dx] != kind) continue;
                n++;
                x += dx;
                y += dy;
                xx += dx * dx;
                xy += dx * dy;
                yy += dy * dy;
            }
        }
        x /= n;
        y /= n;
        xx = xx / n - x * x;
        xy = xy / n - x * y;
        yy = yy / n - y * y;
        double middle = (xx + yy) / 2, off = Math.sqrt((xx - yy) * (xx - yy) / 4 + xy * xy);
        return (middle + off) / Math.max(1e-6, middle - off);
    }

    /** Whether something tall begins in front of it in most of its columns. Then this is a colorful part of that, or something behind it. */
    private boolean isPartOfSomething(Found f, double away) {
        double up = view.mount.up, half = f.kind.thick / 2;
        double rim = up / Math.tan(Math.atan((up - half) / away) + Math.asin(half / Math.hypot(away, up - half))); // the floor right in front of it
        int from = Math.max(0, (int) Math.round(f.column - f.radius / 2)), to = Math.min(width - 1, (int) Math.round(f.column + f.radius / 2)), n = 0;
        for (int col = from; col <= to; col++) if (up * (1 - begins[col] / rim) > HIDES) n++;
        return 2 * n > to - from + 1;
    }

    /** Counts pixels of this kind in a circle. */
    private void disc(int row, int col, double radius) {
        inside = pixels = 0;
        int far = (int) radius;
        for (int y = Math.max(0, row - far); y <= Math.min(height - 1, row + far); y++) {
            int half = (int) Math.sqrt(radius * radius - (y - row) * (y - row));
            int from = Math.max(0, col - half), to = Math.min(width, col + half + 1);
            inside += box(y, from, y + 1, to);
            pixels += to - from;
        }
    }

    private void sum() {
        Arrays.fill(sums, 0, width + 1, 0);
        for (int row = 0; row < height; row++) {
            int line = 0, i = (row + 1) * (width + 1);
            sums[i] = 0;
            for (int col = 0; col < width; col++) {
                if (kindOf[row * width + col] == kind) line++;
                sums[i + col + 1] = sums[i + col - width] + line;
            }
        }
    }

    /** How many pixels of this kind are in these rows and columns, without the last ones. */
    private int box(int row0, int col0, int row1, int col1) {
        int top = Math.max(0, row0) * (width + 1), bottom = Math.min(height, row1) * (width + 1);
        int from = Math.max(0, col0), to = Math.min(width, col1);
        return sums[bottom + to] - sums[bottom + from] - sums[top + to] + sums[top + from];
    }

    private BallSighting place(Found f) {
        double[] p = new double[3];
        view.mount.toRobot(1, (width / 2.0 - f.column - 0.5) / view.focal, (height / 2.0 - f.row - 0.5) / view.focal, p);
        double ahead = p[0] - view.mount.forward, left = p[1] - view.mount.left, share = (f.kind.thick / 2 - view.mount.up) / (p[2] - view.mount.up);
        return new BallSighting(f.kind, view.mount.forward + share * ahead, view.mount.left + share * left, share * Math.hypot(ahead, left));
    }
}
