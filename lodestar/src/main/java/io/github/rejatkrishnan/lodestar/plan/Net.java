package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import java.util.ArrayList;
import java.util.List;

/**
 * Every line that a tight rope can take between the things on the field, for a robot that keeps so much room around it.
 *
 * <p>The rope shows where the middle of the robot goes. It stays so far away from everything that the robot can turn any way there without
 * touching something. So around each corner of a box, and around each round thing, stands a post that is as thick as that. The lines
 * between these posts only have to be found once. For a way from one place to another, some lines from the start to the posts and from the
 * posts to the goal join them.
 */
final class Net {
    private static final double TINY = 1e-6;

    /** An edge of a post is looked at in so many pieces. This is where the middle of each one is. */
    private static final int PIECES = 120;
    private static final double[] PIECE_X = new double[PIECES], PIECE_Y = new double[PIECES];

    static {
        for (int k = 0; k < PIECES; k++) {
            PIECE_X[k] = Math.cos((k + 0.5) * 2 * Math.PI / PIECES);
            PIECE_Y[k] = Math.sin((k + 0.5) * 2 * Math.PI / PIECES);
        }
    }

    /**
     * Where a robot can't turn because it stands next to something, it first goes straight to where it can, in one of so many directions and
     * at most so far. It gets away from everything at least at this angle (as a sine).
     */
    private static final int DIRECTIONS = 24;
    private static final double FARTHEST = 36, STEP = 0.5, AWAY = 0.34;

    /** Of these places, it only tries those that are not much farther away than the closest one. */
    private static final double NOT_MUCH = 2.5, OR_SO = 3;

    /** A bend at such a place costs time like so many inches for a quarter turn. */
    private static final double BEND = 4;

    /** Where a rope lies against several posts in a row, it counts only those that it needs, because each one costs it so many inches. */
    private static final double POST = 1e-3;

    private static final class Line {
        int from = -1, to = -1; // the posts, or -1 for an end of the rope
        boolean fromLeft, toLeft; // whether the rope goes around them to the left
        double way, length;
        final List<Line> next = new ArrayList<>(); // where the rope can go on
        final List<Double> bends = new ArrayList<>(); // and how many inches of its post it follows until there

        // While it looks for a way:
        Place place; // the one at an end of the rope
        double cost;
        Line before;
    }

    /** A place where the robot can turn, next to an end of its way. */
    private static final class Place {
        double x, y, inches, way = Double.NaN; // how far from that end, and which way from there
    }

    /** So many inches the robot stays away from everything. */
    final double room;

    private final double length, width, wall, reach, turns, field, corner;
    private final Obstacle[] things;

    private final int posts;
    private final double[] x, y, thick;
    private final boolean[] round; // whether a post is a round thing. Otherwise it is a corner, where two sides meet that look
    private final double[] beforeX, beforeY, afterX, afterY; // this way and that way
    private final boolean[][] free; // at which pieces of its edge the robot can be
    private final List<Line> lines = new ArrayList<>();
    private final List<List<Line>> leaving = new ArrayList<>(); // those that begin at each post, on its right and on its left

    /**
     * @param narrow true for ways through gaps where the robot only fits if it doesn't turn
     * @param wall inches from the middle of the field to a wall
     */
    Net(double length, double width, boolean narrow, double room, double wall, List<Obstacle> things) {
        this.length = length;
        this.width = width;
        this.room = room;
        this.wall = wall;
        this.things = things.toArray(new Obstacle[0]);
        corner = Math.hypot(length, width) / 2;
        turns = corner + room;
        reach = narrow ? Math.min(length, width) / 2 + room : turns;
        field = wall - reach;
        int n = 0;
        for (Obstacle o : things) n += o.cornersX.length;
        posts = n;
        x = new double[n];
        y = new double[n];
        thick = new double[n];
        round = new boolean[n];
        beforeX = new double[n];
        beforeY = new double[n];
        afterX = new double[n];
        afterY = new double[n];
        free = new boolean[n][PIECES];
        n = 0;
        for (Obstacle o : things) {
            for (int i = 0, corners = o.cornersX.length; i < corners; i++, n++) {
                x[n] = o.cornersX[i];
                y[n] = o.cornersY[i];
                thick[n] = o.radius;
                round[n] = o.isRound();
                beforeX[n] = o.looksX[(i + corners - 1) % corners];
                beforeY[n] = o.looksY[(i + corners - 1) % corners];
                afterX[n] = o.looksX[i];
                afterY[n] = o.looksY[i];
            }
        }
        for (int i = 0; i < posts; i++) {
            for (int k = 0; k < PIECES; k++) {
                free[i][k] = isOutside(i, PIECE_X[k], PIECE_Y[k]) && isAway(x[i] + around(i) * PIECE_X[k], y[i] + around(i) * PIECE_Y[k], reach);
            }
            leaving.add(new ArrayList<>());
            leaving.add(new ArrayList<>());
        }
        for (int i = 0; i < posts; i++) {
            for (int k = 0; k < posts; k++) {
                if (i == k) continue;
                for (int sides = 0; sides < 4; sides++) {
                    Line l = line(null, i, sides < 2, null, k, sides % 2 == 0);
                    if (l == null) continue;
                    lines.add(l);
                    leaving(i, sides < 2).add(l);
                }
            }
        }
        for (Line l : lines) join(l);
    }

    private List<Line> leaving(int post, boolean left) {
        return leaving.get(2 * post + (left ? 1 : 0));
    }

    /** How far the middle of the robot stays away from the middle of a post. */
    private double around(int post) {
        return thick[post] + reach;
    }

    /** Whether the robot can turn any way there. */
    boolean canTurn(double px, double py) {
        return isAway(px, py, turns);
    }

    /** Whether everything is at least so many inches away from a place. */
    private boolean isAway(double px, double py, double inches) {
        if (wall - Math.max(Math.abs(px), Math.abs(py)) < inches - TINY) return false;
        for (Obstacle o : things) if (!o.isAway(px, py, inches - TINY)) return false;
        return true;
    }

    /** Whether the rope can touch a post on this side, seen from its middle. At a corner, the thing itself is in the way on most sides. */
    private boolean isOutside(int post, double toX, double toY) {
        return round[post] || beforeX[post] * toY - beforeY[post] * toX > -TINY && toX * afterY[post] - toY * afterX[post] > -TINY;
    }

    private static void add(List<Line> all, Line one) {
        if (one != null) all.add(one);
    }

    /** The straight line from a place or a post to another one, or null if there is none or something is in its way. */
    private Line line(Place start, int from, boolean fromLeft, Place end, int to, boolean toLeft) {
        double ax = start != null ? start.x : x[from], ay = start != null ? start.y : y[from];
        double bx = end != null ? end.x : x[to], by = end != null ? end.y : y[to];
        double a = start != null ? 0 : fromLeft ? around(from) : -around(from), b = end != null ? 0 : toLeft ? around(to) : -around(to);
        double dx = bx - ax, dy = by - ay, far = Math.sqrt(dx * dx + dy * dy);
        if (Math.abs(b - a) > far) return null; // one of these posts is inside the other
        double lean = far > 0 ? (b - a) / far : 0, straight = Math.sqrt(1 - lean * lean); // the same as in Rope.tangent
        double leftX = far > 0 ? (dx * lean - dy * straight) / far : 0, leftY = far > 0 ? (dx * straight + dy * lean) / far : 1;
        if (start == null && !isOutside(from, fromLeft ? -leftX : leftX, fromLeft ? -leftY : leftY)) return null;
        if (end == null && !isOutside(to, toLeft ? -leftX : leftX, toLeft ? -leftY : leftY)) return null;
        double x0 = ax - a * leftX, y0 = ay - a * leftY, x1 = bx - b * leftX, y1 = by - b * leftY;
        double farthest = Math.max(Math.max(Math.abs(x0), Math.abs(y0)), Math.max(Math.abs(x1), Math.abs(y1)));
        if (farthest > field + TINY) return null;
        for (Obstacle o : things) if (!o.isAwayFromLine(x0, y0, x1, y1, reach - TINY)) return null;
        Line l = new Line();
        l.way = Math.atan2(-leftX, leftY);
        l.from = from;
        l.fromLeft = fromLeft;
        l.to = to;
        l.toLeft = toLeft;
        l.length = Math.hypot(x1 - x0, y1 - y0);
        return l;
    }

    /** Notes with which lines the rope can go on after this one. */
    private void join(Line line) {
        List<Line> all = leaving(line.to, line.toLeft);
        for (int i = 0; i < all.size(); i++) {
            Line next = all.get(i);
            double turn = Rope.turned(line.way, next.way, line.toLeft ? 1 : -1);
            if (!isFree(line, turn)) continue;
            line.next.add(next);
            line.bends.add(turn * around(line.to));
        }
    }

    /** Whether the rope can turn so far around the post at the end of a line, without anything else in the way. */
    private boolean isFree(Line line, double turn) {
        if (turn > Rope.TOO_FAR) return false;
        double piece = 2 * Math.PI / PIECES, side = line.toLeft ? 1 : -1, from = line.way - side * Math.PI / 2, to = from + side * turn;
        double high = Math.max(from, to);
        for (int k = (int) Math.ceil(Math.min(from, to) / piece - 0.5); (k + 0.5) * piece < high; k++) {
            if (!free[line.to][Math.floorMod(k, PIECES)]) return false;
        }
        return true;
    }

    private double toWall(double px, double py, double c, double s) {
        double ac = Math.abs(c), as = Math.abs(s);
        return wall - Math.max(Math.abs(px) + (length * ac + width * as) / 2, Math.abs(py) + (length * as + width * ac) / 2);
    }

    /**
     * How far away from everything the robot is, walls included. Below 0, so many inches of it are inside of something. Where one of its
     * corners points at another one, it may be a little farther away.
     */
    double clearance(double px, double py, double c, double s) {
        return clearance(px, py, c, s, Double.MAX_VALUE);
    }

    /** The same, or {@code most} if everything is farther away than that. */
    double clearance(double px, double py, double c, double s, double most) {
        double least = Math.min(most, toWall(px, py, c, s));
        for (Obstacle o : things) {
            double dx = o.x - px, dy = o.y - py, far = least + o.farthest + corner;
            if (far < 0 || dx * dx + dy * dy < far * far) least = Math.min(least, o.clearance(px, py, c, s, length / 2, width / 2));
        }
        return least;
    }

    /** The same exactly. That takes longer. */
    double distance(double px, double py, double c, double s) {
        double least = clearance(px, py, c, s), a = length / 2, b = width / 2;
        if (least <= 0) return least;
        least = toWall(px, py, c, s);
        double x0 = px - a * c + b * s, y0 = py - a * s - b * c; // back right corner
        for (int i = 0; i < 4; i++) { // back right to front right, front left, back left and back right
            double go = i % 2 == 0 ? length : width, wx = i % 2 == 0 ? c : -s, wy = i % 2 == 0 ? s : c, sign = i < 2 ? 1 : -1;
            double x1 = x0 + sign * go * wx, y1 = y0 + sign * go * wy;
            for (Obstacle o : things) if (!o.isAwayFromLine(x0, y0, x1, y1, least)) least = Math.min(least, o.distanceToLine(x0, y0, x1, y1));
            x0 = x1;
            y0 = y1;
        }
        return least;
    }

    /** The closest places where a robot that stands there can turn, or where it can have turned before it comes there. */
    private List<Place> places(Pose p) {
        List<Place> all = new ArrayList<>();
        Place here = new Place();
        here.x = p.x;
        here.y = p.y;
        if (canTurn(p.x, p.y)) {
            all.add(here);
            return all;
        }
        double c = Math.cos(p.heading), s = Math.sin(p.heading), has = clearance(p.x, p.y, c, s), closest = FARTHEST;
        for (int i = 0; i < DIRECTIONS; i++) {
            double way = 2 * Math.PI * i / DIRECTIONS, dx = Math.cos(way), dy = Math.sin(way);
            for (double far = STEP; far <= FARTHEST; far += STEP) {
                double px = p.x + far * dx, py = p.y + far * dy;
                if (clearance(px, py, c, s) < Math.min(room, has + AWAY * far) - TINY) break;
                if (!canTurn(px, py)) continue;
                Place there = new Place();
                there.x = px;
                there.y = py;
                there.inches = far;
                there.way = way;
                all.add(there);
                closest = Math.min(closest, far);
                break;
            }
        }
        for (int i = all.size() - 1; i >= 0; i--) if (all.get(i).inches > NOT_MUCH * closest + OR_SO) all.remove(i);
        if (all.isEmpty() && isAway(p.x, p.y, reach)) all.add(here); // in the middle of a gap
        return all;
    }

    private static double bend(double before, double after) {
        return Double.isNaN(before) || Double.isNaN(after) ? 0 : BEND * (1 - Math.cos(after - before));
    }

    /**
     * The same for a robot that already drives this {@code way}. It first goes on for so many inches, as far as there is room. If it has to
     * turn back there by more than {@code back}, the rope only begins there.
     */
    Rope find(Pose from, double way, double inches, double back, Pose to) {
        double c = Math.cos(from.heading), s = Math.sin(from.heading), least = Math.min(room, clearance(from.x, from.y, c, s)), on = 0;
        while (on < inches && clearance(from.x + on * Math.cos(way), from.y + on * Math.sin(way), c, s) > least - TINY) on += STEP;
        on = Math.max(0, Math.min(inches, on) - STEP);
        Pose there = new Pose(from.x + on * Math.cos(way), from.y + on * Math.sin(way), from.heading);
        Rope rope = find(there, to);
        return rope == null || on == 0 || Math.abs(Angles.wrap(rope.firstWay() - way)) > back ? rope : rope.after(from.x, from.y);
    }

    /** The shortest way from one place to another, or null if there is none. */
    Rope find(Pose from, Pose to) {
        List<Place> starts = places(from), ends = places(to);
        List<Line> all = new ArrayList<>(lines), first = new ArrayList<>(), last = new ArrayList<>();
        Line best = null;
        Place goal = null;
        double least = Double.MAX_VALUE;
        for (int i = 0; i < ends.size(); i++) {
            Place end = ends.get(i);
            int before = last.size();
            for (int post = 0; post < posts; post++) {
                add(last, line(null, post, true, end, -1, true));
                add(last, line(null, post, false, end, -1, true));
            }
            for (int k = before; k < last.size(); k++) last.get(k).place = end;
        }
        for (int i = 0; i < starts.size(); i++) {
            Place start = starts.get(i);
            int before = first.size();
            for (int post = 0; post < posts; post++) {
                add(first, line(start, -1, true, null, post, true));
                add(first, line(start, -1, true, null, post, false));
            }
            for (int k = before; k < first.size(); k++) {
                Line l = first.get(k);
                l.place = start;
                l.cost = start.inches + bend(start.way, l.way) + l.length;
                join(l);
            }
            for (int k = 0; k < ends.size(); k++) { // straight there
                Place end = ends.get(k);
                Line l = line(start, -1, true, end, -1, true);
                if (l == null) continue;
                l.place = start;
                double cost = start.inches + bend(start.way, l.way) + l.length + bend(l.way, end.way + Math.PI) + end.inches;
                if (cost >= least) continue;
                least = cost;
                best = l;
                best.before = null;
                goal = end;
            }
        }
        for (int i = 0; i < lines.size(); i++) lines.get(i).cost = Double.MAX_VALUE;
        all.addAll(first);
        for (boolean shorter = true; shorter; ) {
            shorter = false;
            for (int i = all.size() - 1; i >= 0; i--) {
                Line l = all.get(i);
                if (l.cost >= least) continue;
                for (int k = 0; k < l.next.size(); k++) {
                    Line next = l.next.get(k);
                    double cost = l.cost + l.bends.get(k) + next.length + POST;
                    if (cost >= next.cost - TINY) continue;
                    next.cost = cost;
                    next.before = l;
                    shorter = true;
                }
            }
        }
        for (int i = 0; i < last.size(); i++) {
            Line l = last.get(i);
            for (int k = 0; k < all.size(); k++) {
                Line before = all.get(k);
                if (before.to != l.from || before.toLeft != l.fromLeft || before.cost >= least) continue;
                double turn = Rope.turned(before.way, l.way, l.fromLeft ? 1 : -1);
                double cost = before.cost + turn * around(l.from) + l.length + POST + bend(l.way, l.place.way + Math.PI) + l.place.inches;
                if (cost >= least || !isFree(before, turn)) continue;
                least = cost;
                best = l;
                best.before = before;
                goal = l.place;
            }
        }
        return best == null ? null : rope(from, best, goal, to);
    }

    private Rope rope(Pose from, Line last, Place end, Pose to) {
        List<Line> way = new ArrayList<>();
        for (Line l = last; l != null; l = l.before) way.add(0, l);
        Rope rope = new Rope();
        Place start = way.get(0).place;
        rope.add(from.x, from.y, 0, 0);
        if (start.inches > 0) rope.add(start.x, start.y, 0, 0);
        for (int i = 1; i < way.size(); i++) {
            int post = way.get(i).from;
            rope.add(x[post], y[post], way.get(i).fromLeft ? around(post) : -around(post), thick[post]);
        }
        if (end.inches > 0) rope.add(end.x, end.y, 0, 0);
        rope.add(to.x, to.y, 0, 0);
        rope.pull();
        return rope;
    }
}
