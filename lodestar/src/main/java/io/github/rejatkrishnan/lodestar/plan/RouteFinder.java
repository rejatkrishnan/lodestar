package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.control.DriveModel;
import io.github.rejatkrishnan.lodestar.control.SpeedPlan;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.path.PathBuilder;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.PriorityQueue;

/**
 * Finds the quickest way from one place to another that touches nothing.
 *
 * <ol>
 *   <li>It searches a grid of the field for short ways around everything, with different amounts of room.
 *   <li>It turns each into smooth paths, with wider and tighter corners.
 *   <li>It checks the real outline of the robot at every inch of each path, turning included.
 *   <li>It works out how long each takes this robot, and keeps the quickest.
 * </ol>
 *
 * <p>One search takes long enough on a Control Hub to be noticed, so do it on another thread or during INIT.
 * An object of this class remembers nothing between searches, so any thread may use it.
 */
public final class RouteFinder {
    /** A path and how long it should take. */
    public static final class Route {
        public final Path path;
        public final double seconds;

        final boolean forward;

        Route(Path path, double seconds, boolean forward) {
            this.forward = forward;
            this.path = path;
            this.seconds = seconds;
        }
    }

    private static final double CELL = 2;
    /** This close to an end, the robot has already turned the way it has to face there. */
    private static final double STRAIGHT_IN = 9;

    private final double length, width, wall, margin;
    private final List<Obstacle> fixed;
    private final DriveModel model;
    private final double grip, most;
    private double lookAhead;

    /**
     * @param wall inches from the middle of the field to a wall
     * @param margin inches to stay clear of everything on the way
     * @param most the hardest push the robot may get, in in/s^2
     */
    public RouteFinder(double length, double width, double wall, double margin, List<Obstacle> fixed,
            DriveModel model, double grip, double most) {
        this.length = length;
        this.width = width;
        this.wall = wall;
        this.margin = margin;
        this.fixed = new ArrayList<>(fixed);
        this.model = model;
        this.grip = grip;
        this.most = most;
    }

    /**
     * Prefers to drive with the front of the robot first, where its camera looks, when that takes at most this
     * many seconds longer. Call it before the first search.
     */
    public void lookAhead(double worthSeconds) {
        lookAhead = worthSeconds;
    }

    /** Things that never move. */
    public List<Obstacle> fixed() {
        return fixed;
    }

    /**
     * The quickest route, or null when every way is blocked.
     *
     * <p>Something the robot already touches, or has to touch at the end, such as a wall it starts against,
     * is allowed there and nowhere else.
     *
     * @param others things that move, such as other robots, where they are expected to be
     */
    public Route find(Pose from, Pose to, List<Obstacle> others, double volts) {
        List<Obstacle> all = new ArrayList<>(fixed);
        all.addAll(others);
        // Another robot standing where this one has to be cannot be driven around.
        for (Obstacle o : others) if (o.touches(to, length, width, 0)) return null;
        if (from.distanceTo(to) < 1) return new Route(null, 0.3, false);

        List<List<Vec2>> ways = new ArrayList<>();
        ways.add(Arrays.asList(from.position(), to.position()));
        for (double extra : new double[] {0, 3}) {
            List<Vec2> way = search(from, to, all, extra, Double.NaN);
            if (way != null && !ways.contains(way)) ways.add(way);
        }
        Route best = null;
        for (List<Vec2> way : ways) {
            for (int style = 0; style < 2; style++) best = quicker(best, from, to, way, style, all, volts);
            for (int style = FORWARD; style <= FORWARD_LATER; style++) best = quicker(best, from, to, way, style, all, volts);
            if (best != null && way.size() == 2) return best; // nothing beats a clear straight line
        }
        if (best != null) return best;
        // Too narrow to turn in. Go through sideways or straight, and turn before or after it.
        for (int late = 0; late < 2; late++) {
            List<Vec2> way = search(from, to, all, 0, late == 1 ? from.heading : to.heading);
            if (way != null) best = quicker(best, from, to, way, late == 1 ? LATE : EARLY, all, volts);
        }
        if (best != null || from.distanceTo(to) > 60) return best;
        // A short hop with a big turn between two tight places: swing out to one side to make room for it.
        Vec2 middle = from.position().plus(to.position()).times(0.5);
        Vec2 across = to.position().minus(from.position()).unit();
        for (double out : new double[] {5, -5, 10, -10, 15, -15}) {
            List<Vec2> way = Arrays.asList(from.position(),
                    new Vec2(middle.x - across.y * out, middle.y + across.x * out), to.position());
            for (int style = 0; style < 2; style++) best = quicker(best, from, to, way, style, all, volts);
        }
        return best;
    }

    private static final int STRAIGHT_ENDS = 1, EARLY = 2, LATE = 3, FORWARD = 4, FORWARD_LATER = 5;

    private Route quicker(Route best, Pose from, Pose to, List<Vec2> way, int style, List<Obstacle> all, double volts) {
        for (double corner : way.size() == 2 ? new double[] {0} : style == EARLY || style == LATE ? new double[] {6, 3, 1} : new double[] {16, 9, 4}) {
            Path path = build(from, to, way, corner, style);
            if (path == null || !clear(path, from, to, all)) continue;
            SpeedPlan plan = SpeedPlan.compute(path, model, volts, grip, most, 8);
            double seconds = SpeedPlan.estimateSeconds(path, plan, model, volts, grip, most);
            double head = (style >= FORWARD ? lookAhead : 0) - (best != null && best.forward ? lookAhead : 0);
            if (best == null || seconds < best.seconds + head) best = new Route(path, seconds, style >= FORWARD);
        }
        return best;
    }

    /** True when the robot can follow the path without touching anything in the list. */
    public boolean clear(Path path, Pose from, Pose to, List<Obstacle> all) {
        return firstTouch(path, 0, from, to, all) < 0;
    }

    /** Inches along the path to the first place where the robot would touch something, or -1. */
    public double firstTouch(Path path, double start, Pose from, Pose to, List<Obstacle> all) {
        int steps = Math.max(2, (int) Math.ceil(path.length() / 1.0));
        for (int i = (int) (start / path.length() * steps); i <= steps; i++) {
            Pose p = path.poseAt(i / (double) steps);
            // Less room is needed close to the ends, where the robot may have to touch something.
            double near = Math.min(from == null ? 99 : p.distanceTo(from), p.distanceTo(to));
            double room = Math.min(margin, near * 0.35 - 0.6);
            double ex = reachX(p.heading) + Math.min(room, 1), ey = reachY(p.heading) + Math.min(room, 1);
            if (Math.abs(p.x) + ex > wall + 0.7 || Math.abs(p.y) + ey > wall + 0.7) return i * path.length() / steps;
            for (Obstacle o : all) if (o.touches(p, length, width, room)) return i * path.length() / steps;
        }
        return -1;
    }

    private double reachX(double heading) {
        return (Math.abs(Math.cos(heading)) * length + Math.abs(Math.sin(heading)) * width) / 2;
    }

    private double reachY(double heading) {
        return (Math.abs(Math.sin(heading)) * length + Math.abs(Math.cos(heading)) * width) / 2;
    }

    // ---- From corners to a path ----------------------------------------------------------------------------

    /** @param style where to turn: all along, not in the first and last inches, or only in the first or last piece */
    private Path build(Pose from, Pose to, List<Vec2> way, double corner, int style) {
        List<Vec2> points = new ArrayList<>(way);
        int first = 1, last = points.size() - 1;
        if (style >= FORWARD) return buildForward(from, to, way, corner, style == FORWARD ? 0 : 8);
        if (style == STRAIGHT_ENDS) {
            Vec2 a = points.get(0), b = points.get(1);
            double room = a.distanceTo(b);
            // On a short hop the turn gets more of the room.
            double straight = Math.min(STRAIGHT_IN, a.distanceTo(points.get(last)) * 0.25);
            if (room > straight + 2) {
                points.add(1, a.plus(b.minus(a).times(straight / room)));
                first = 2;
                last++;
            }
            Vec2 y = points.get(points.size() - 1), z = points.get(points.size() - 2);
            room = y.distanceTo(z);
            if (room > straight + 2) {
                points.add(points.size() - 1, y.plus(z.minus(y).times(straight / room)));
            }
        }
        if (style == EARLY) last = 1;
        if (style == LATE) first = last;
        double total = 0;
        for (int i = first; i <= last; i++) total += points.get(i).distanceTo(points.get(i - 1));
        double turn = Angles.wrap(to.heading - from.heading), gone = 0;
        PathBuilder path = Path.from(from).cornerRadius(corner);
        for (int i = 1; i < points.size(); i++) {
            Vec2 p = points.get(i);
            if (i >= first && i <= last) gone += p.distanceTo(points.get(i - 1));
            if (p.distanceTo(points.get(i - 1)) < 0.1) continue;
            double share = total < 1e-6 ? 1 : Math.min(1, gone / total);
            path.lineTo(p.x, p.y).turnTo(Math.toDegrees(from.heading + turn * share));
        }
        return path.build();
    }

    /** Turns to face where it is going, drives there front first, and turns to the final heading at the end. */
    private Path buildForward(Pose from, Pose to, List<Vec2> way, double corner, double lead) {
        PathBuilder path = Path.from(from).cornerRadius(corner);
        double total = 0, gone = 0;
        for (int i = 1; i < way.size(); i++) total += way.get(i).distanceTo(way.get(i - 1));
        double before = lead + Math.min(20, total * 0.3), after = total - Math.min(26, total * 0.4);
        if (total < 40) return null;
        for (int i = 1; i < way.size(); i++) {
            Vec2 a = way.get(i - 1), b = way.get(i);
            double piece = a.distanceTo(b);
            if (piece < 0.1) continue;
            double along = Math.toDegrees(Math.atan2(b.y - a.y, b.x - a.x));
            double[] cuts = {lead - gone, before - gone, after - gone, piece};
            double done = 0;
            for (double cut : cuts) {
                if (cut <= done + 1 && cut != piece) continue;
                double end = Math.min(cut, piece);
                if (end <= done + 0.1) continue;
                Vec2 p = a.plus(b.minus(a).times(end / piece));
                boolean turning = gone + end > after + 0.5;
                double share = turning ? (gone + end - after) / (total - after) : 0;
                boolean leaving = gone + end <= lead + 0.01;
                double heading = leaving ? from.headingDegrees() : turning ? along + Math.toDegrees(Angles.wrap(to.heading - Math.toRadians(along))) * share : along;
                path.lineTo(p.x, p.y).turnTo(share > 0.999 ? to.headingDegrees() : heading);
                done = end;
            }
            gone += piece;
        }
        return path.build();
    }

    // ---- Search ----------------------------------------------------------------------------------------------

    /**
     * Corner points of a short way around everything, or null.
     *
     * @param heading the way the robot faces all along, or NaN when it may turn
     */
    private List<Vec2> search(Pose from, Pose to, List<Obstacle> all, double extra, double heading) {
        int n = 2 * (int) Math.floor(wall / CELL) + 1;
        double low = -(n / 2) * CELL;
        double around = Math.hypot(length, width) / 2 + Math.min(margin, 1) + extra;
        boolean[] open = new boolean[n * n];
        for (int i = 0; i < n; i++) {
            for (int j = 0; j < n; j++) open[i * n + j] = fits(low + i * CELL, low + j * CELL, from, to, all, around, heading);
        }
        int start = nearest(from, open, n, low), goal = nearest(to, open, n, low);
        if (start < 0 || goal < 0) return null;
        double[] cost = new double[n * n];
        int[] before = new int[n * n];
        Arrays.fill(cost, Double.MAX_VALUE);
        cost[start] = 0;
        before[start] = start;
        PriorityQueue<double[]> queue = new PriorityQueue<>((a, b) -> Double.compare(a[0], b[0]));
        queue.add(new double[] {0, start, 0});
        int gi = goal / n, gj = goal % n;
        while (!queue.isEmpty()) {
            double[] top = queue.poll();
            int at = (int) top[1];
            if (top[2] > cost[at]) continue;
            if (at == goal) break;
            int i = at / n, j = at % n;
            for (int di = -1; di <= 1; di++) {
                for (int dj = -1; dj <= 1; dj++) {
                    int ni = i + di, nj = j + dj;
                    if ((di == 0 && dj == 0) || ni < 0 || nj < 0 || ni >= n || nj >= n || !open[ni * n + nj]) continue;
                    double c = cost[at] + Math.sqrt(di * di + dj * dj);
                    if (c >= cost[ni * n + nj] - 1e-9) continue;
                    cost[ni * n + nj] = c;
                    before[ni * n + nj] = at;
                    queue.add(new double[] {c + Math.hypot(ni - gi, nj - gj), ni * n + nj, c});
                }
            }
        }
        if (cost[goal] == Double.MAX_VALUE) return null;
        List<Vec2> cells = new ArrayList<>();
        for (int at = goal; ; at = before[at]) {
            cells.add(0, new Vec2(low + at / n * CELL, low + at % n * CELL));
            if (at == start) break;
        }
        cells.set(0, from.position());
        if (cells.size() == 1) cells.add(to.position());
        else cells.set(cells.size() - 1, to.position());
        // Pull the string tight: skip every corner that can be skipped.
        List<Vec2> out = new ArrayList<>();
        out.add(cells.get(0));
        int at = 0;
        while (at < cells.size() - 1) {
            int next = cells.size() - 1;
            while (next > at + 1 && !lineFits(cells.get(at), cells.get(next), from, to, all, around, heading)) next--;
            out.add(cells.get(next));
            at = next;
        }
        return out;
    }

    private boolean lineFits(Vec2 a, Vec2 b, Pose from, Pose to, List<Obstacle> all, double around, double heading) {
        int steps = (int) Math.ceil(a.distanceTo(b));
        for (int i = 1; i < steps; i++) {
            double f = i / (double) steps;
            if (!fits(a.x + (b.x - a.x) * f, a.y + (b.y - a.y) * f, from, to, all, around, heading)) return false;
        }
        return true;
    }

    private boolean fits(double x, double y, Pose from, Pose to, List<Obstacle> all, double around, double heading) {
        // Near the ends the robot faces a known way, so its real outline counts. Elsewhere it may be turning.
        double a = Math.hypot(x - from.x, y - from.y), b = Math.hypot(x - to.x, y - to.y);
        if (Math.min(a, b) < STRAIGHT_IN + 1) {
            Pose p = new Pose(x, y, a < b ? from.heading : to.heading);
            if (Math.abs(x) + reachX(p.heading) > wall + 0.7 || Math.abs(y) + reachY(p.heading) > wall + 0.7) return false;
            for (Obstacle o : all) if (o.touches(p, length, width, Math.min(a, b) * 0.35 - 0.6)) return false;
            return true;
        }
        if (!Double.isNaN(heading)) {
            Pose p = new Pose(x, y, heading);
            double room = margin + 0.3;
            if (Math.abs(x) + reachX(heading) + room > wall + 1 || Math.abs(y) + reachY(heading) + room > wall + 1) return false;
            for (Obstacle o : all) if (o.touches(p, length, width, room)) return false;
            return true;
        }
        if (Math.max(Math.abs(x), Math.abs(y)) + around > wall + 1) return false;
        for (Obstacle o : all) if (o.distanceTo(x, y) < around) return false;
        return true;
    }

    private static int nearest(Pose p, boolean[] open, int n, double low) {
        int best = -1;
        double least = 5;
        for (int i = 0; i < n; i++) {
            for (int j = 0; j < n; j++) {
                double d = Math.hypot(low + i * CELL - p.x, low + j * CELL - p.y);
                if (open[i * n + j] && d < least) {
                    least = d;
                    best = i * n + j;
                }
            }
        }
        return best;
    }
}
