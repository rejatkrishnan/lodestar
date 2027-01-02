package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Every line that a tight rope can take between the things on the field, for a robot that keeps so much room around it.
 *
 * <p>The rope shows where the middle of the robot goes. It stays so far away from everything that the robot can turn any way there without
 * touching something. So around each corner of a box, and around each round thing, stands a post that is as thick as that. The lines
 * between these posts only have to be found once. For a way from one place to another, some lines from the start to the posts and from the
 * posts to the goal join them.
 *
 * <p>For plain wheels, the rope shows where the point goes that the robot turns around, and the robot always faces along the rope.
 */
final class Net {
    /** So many inches don't count, because computers round. */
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

    /** A bend at such a place costs time like so many inches for a quarter turn. With plain wheels, the robot has to stop there. */
    private static final double BEND = 4, STOP = 12;

    /** With plain wheels, turning on the spot costs time like so many inches, and so many more for each radian. It is none below the last number. */
    private static final double TURN = 8, PER_RADIAN = 10, NO_TURN = 0.1;

    /**
     * While it turns where there is little room, it looks around after each step of so many radians. It may already be very close to
     * something there, and then it hardly comes closer to that, by so many inches. Only when it goes as close to everything as it can, it
     * may be a little more.
     */
    private static final double TURNS_BY = Math.toRadians(10), HARDLY_CLOSER = 0.1, CLOSER = 0.4;

    /**
     * Before it turns later than at the start, it looks after each so many steps whether it has room, and only for turns of more radians
     * than this. Of the places that it gets to that way, it tries those that are not much farther away than the closest one.
     */
    private static final int TURNS_EACH = 4;
    private static final double TURNS_ENOUGH = Math.toRadians(44), NOT_MUCH_MORE = 1.3;

    /**
     * Where it can't turn on the spot, a robot with plain wheels leaves in a curve that bends by at most so many radians per inch, and only
     * as much as there is room for. It would like to have some more room than it needs there. If it gets stuck, it may come closer by so
     * many inches. It goes straight for a few inches first, and needs some more until it bends that much. From there on, the line of its
     * way only has a point every so many steps. When something has pushed it against the HIVE, it may have to bend its way much sooner than
     * that, by this share.
     */
    private static final double[] CURVES = {0.12, 0.05}, CURVES_CLOSER = {-0.4, 0.02, 0.25, 0.6};
    private static final double STRAIGHT = 2, EASES = 5, AT_ONCE = 0.25;
    private static final int TRIES = 4, POINTS = 4;

    /**
     * Next to a wall, such a robot only gets away slowly. So much more room it has to have for each inch of its way. On a straight line, it
     * may come closer by so many inches.
     */
    static final double ROLLS_AWAY = 0.015;
    private static final double BESIDE = 0.2;

    /** While it rolls on, it tries to keep so much of its bend. */
    private static final double[] STRAIGHTENS = {1, 0.5, 0};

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
        double turn; // what it costs to turn there first, in inches
        List<double[]> curve; // where it goes until there, if that isn't straight
    }

    /** So many inches the robot stays away from everything, and from the walls while it turns or leaves. Below 0, it may push itself off a wall. */
    final double room, atWall;

    /** The robot among the things that this net goes around. */
    final Surroundings surroundings;

    private final double wall, reach, turns, field;
    private final boolean plain; // the robot has plain wheels: it can't go anywhere without facing that way or the other one
    private final double pivot; // how many inches in front of its middle it turns around then. That is the point that follows the rope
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
        this(length, width, narrow, room, room, wall, things, false, 0);
    }

    /**
     * @param atWall inches that it has to stay away from a wall next to an end of its way
     * @param plain true for a robot with plain wheels
     * @param pivot how many inches in front of its middle such a robot turns around
     */
    Net(double length, double width, boolean narrow, double room, double atWall, double wall, List<Obstacle> things, boolean plain, double pivot) {
        this.room = room;
        this.atWall = atWall;
        this.wall = wall;
        this.things = things.toArray(new Obstacle[0]);
        this.plain = plain;
        this.pivot = pivot;
        surroundings = new Surroundings(length / 2, width / 2, wall, things);
        turns = Math.hypot(length + 2 * Math.abs(pivot), width) / 2 + room;
        reach = narrow ? (plain ? width : Math.min(length, width)) / 2 + room : turns;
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

    /** How close the robot may be to everything when it goes away from there. It faces the same way all the time. */
    private Surroundings.Limits from(Pose p, double away) {
        return surroundings.new Limits(room, atWall, away, surroundings.each(p), null, 0, !plain);
    }

    /** Where the point is that follows the rope, along x, when the robot stands there. */
    double ropeX(Pose p) {
        return plain ? p.x + pivot * Math.cos(p.heading) : p.x;
    }

    double ropeY(Pose p) {
        return plain ? p.y + pivot * Math.sin(p.heading) : p.y;
    }

    /** Whether a robot with plain wheels that stands there has room to turn so far on the spot. */
    boolean canTurn(Pose p, double turn) {
        double x = ropeX(p), y = ropeY(p);
        return canTurn(x, y) || canTurn(from(p, ROLLS_AWAY), x, y, p.heading, turn);
    }

    private boolean canTurn(Surroundings.Limits limits, double px, double py, double heading, double turn) {
        int steps = (int) Math.ceil(Math.abs(turn) / TURNS_BY);
        if (Math.abs(turn) > Math.PI - TURNS_BY) return false; // nobody knows which way around it goes then
        for (int i = 1; i <= steps; i++) {
            double h = heading + turn * i / steps, c = Math.cos(h), s = Math.sin(h);
            if (!limits.fits(0, px - pivot * c, py - pivot * s, c, s, room < 1 ? CLOSER : HARDLY_CLOSER)) return false;
        }
        return true;
    }

    /**
     * The same as {@link #places} for a robot with plain wheels. It can't slide there. So it turns first, as far as it has room for that,
     * and then goes straight ahead or back.
     */
    private List<Place> rolls(Pose p, double x, double y, boolean curves) {
        Surroundings.Limits limits = from(p, ROLLS_AWAY);
        List<Place> all = curves ? curves(limits, x, y, p.heading, 1) : new ArrayList<>();
        double least = Double.MAX_VALUE;
        for (Place there : all) least = Math.min(least, there.inches);
        for (int i = 0; i < DIRECTIONS; i++) {
            double turn = Angles.wrap(2 * Math.PI * i / DIRECTIONS), heading = p.heading + turn, c = Math.cos(heading), s = Math.sin(heading);
            double costs = Math.abs(turn) < NO_TURN ? 0 : TURN + PER_RADIAN * Math.abs(turn);
            if (!canTurn(limits, x, y, p.heading, turn)) continue;
            for (int way = 1; way >= -1; way -= 2) {
                for (double far = STEP; far <= FARTHEST; far += STEP) {
                    double px = x + way * far * c, py = y + way * far * s;
                    if (!limits.fits(far, px - pivot * c, py - pivot * s, c, s, BESIDE)) break;
                    if (!canTurn(px, py)) continue;
                    Place there = new Place();
                    there.x = px;
                    there.y = py;
                    there.inches = far;
                    there.way = way > 0 ? heading : heading + Math.PI;
                    there.turn = costs;
                    all.add(there);
                    least = Math.min(least, far + costs);
                    break;
                }
            }
        }
        if (all.isEmpty()) all = turnsLater(limits, x, y, p.heading);
        else for (int i = all.size() - 1; i >= 0; i--) if (all.get(i).inches + all.get(i).turn > NOT_MUCH * least + OR_SO) all.remove(i);
        return all.isEmpty() && curves && room < 1 ? curves(limits, x, y, p.heading, AT_ONCE) : all;
    }

    /** Where it comes to in curves to both sides, ahead and back. */
    private List<Place> curves(Surroundings.Limits limits, double x, double y, double heading, double soon) {
        List<Place> all = new ArrayList<>();
        for (int i = 0; i < CURVES_CLOSER.length && all.isEmpty(); i++) {
            for (double most : CURVES) {
                for (int way = 1; way >= -1; way -= 2) {
                    for (int side = 1; side >= -1; side -= 2) {
                        Place there = curve(limits, x, y, heading, way, side * most, CURVES_CLOSER[i], soon);
                        if (there != null) all.add(there);
                    }
                }
            }
        }
        return all;
    }

    /**
     * If there is no other way out, it rolls straight ahead or back first. Somewhere there it may have room to turn a part of the way
     * around, and then it goes straight on from there.
     */
    private List<Place> turnsLater(Surroundings.Limits limits, double x, double y, double heading) {
        List<Place> all = new ArrayList<>();
        double c = Math.cos(heading), s = Math.sin(heading), least = Double.MAX_VALUE;
        for (int way = 1; way >= -1; way -= 2) {
            boolean[][] known = new boolean[DIRECTIONS][2];
            for (int k = 1; k * STEP <= FARTHEST; k++) {
                double on = k * STEP, cornerX = x + way * on * c, cornerY = y + way * on * s;
                if (!limits.fits(on, cornerX - pivot * c, cornerY - pivot * s, c, s, BESIDE)) break;
                if (k % TURNS_EACH != 0) continue;
                for (int i = 0; i < DIRECTIONS; i++) {
                    double turn = Angles.wrap(2 * Math.PI * i / DIRECTIONS), to = heading + turn, tc = Math.cos(to), ts = Math.sin(to);
                    if (Math.abs(turn) < TURNS_ENOUGH || known[i][0] && known[i][1] || !canTurn(limits, cornerX, cornerY, heading, turn)) continue;
                    for (int then = 0; then < 2; then++) {
                        for (double far = STEP; far <= FARTHEST && !known[i][then]; far += STEP) {
                            double px = cornerX + (1 - 2 * then) * far * tc, py = cornerY + (1 - 2 * then) * far * ts;
                            if (!limits.fits(on + far, px - pivot * tc, py - pivot * ts, tc, ts, BESIDE)) break;
                            if (!canTurn(px, py)) continue;
                            Place there = new Place();
                            there.x = px;
                            there.y = py;
                            there.inches = on + far;
                            there.way = then == 0 ? to : to + Math.PI;
                            there.turn = TURN + PER_RADIAN * Math.abs(turn);
                            there.curve = Collections.singletonList(new double[] {cornerX, cornerY});
                            all.add(there);
                            least = Math.min(least, there.inches + there.turn);
                            known[i][then] = true;
                        }
                    }
                }
            }
        }
        for (int i = all.size() - 1; i >= 0; i--) if (all.get(i).inches + all.get(i).turn > NOT_MUCH_MORE * least + OR_SO) all.remove(i);
        return all;
    }

    /**
     * Where a robot with plain wheels comes to when it bends its way as much as it can, or null if it gets stuck before it has room to turn.
     *
     * @param way 1 if it goes ahead, and -1 if it goes back
     * @param most the most radians per inch: above 0 to turn left
     * @param closer so many inches closer it may come than allowed
     * @param soon 1 if it goes straight for a few inches first, and less if it begins to turn sooner
     */
    private Place curve(Surroundings.Limits limits, double x, double y, double heading, int way, double most, double closer, double soon) {
        List<double[]> line = new ArrayList<>();
        int steps = 0;
        for (double far = STEP; far <= FARTHEST; far += STEP) {
            double fits = Double.NaN, tooMuch = 1, bends = most * Math.max(0, Math.min(1, (far / soon - STRAIGHT) / (EASES - STRAIGHT)));
            for (int i = 0; i <= TRIES; i++) {
                double share = i == 0 ? 1 : i == 1 ? 0 : (fits + tooMuch) / 2;
                double h = heading + share * bends * STEP, mid = heading + share * bends * STEP / 2;
                double px = x + way * STEP * Math.cos(mid) - pivot * Math.cos(h), py = y + way * STEP * Math.sin(mid) - pivot * Math.sin(h);
                boolean room = limits.fits(far, px, py, Math.cos(h), Math.sin(h), closer);
                if (room) fits = share;
                else if (i == 1) return null;
                else tooMuch = share;
                if (i == 0 && room) break;
            }
            double mid = heading + fits * bends * STEP / 2;
            x += way * STEP * Math.cos(mid);
            y += way * STEP * Math.sin(mid);
            heading += fits * bends * STEP;
            if (canTurn(x, y)) {
                Place there = new Place();
                there.x = x;
                there.y = y;
                there.inches = far;
                there.way = way > 0 ? heading : heading + Math.PI;
                there.curve = line;
                return there;
            }
            if (far <= EASES || ++steps % POINTS == 0) line.add(new double[] {x, y});
        }
        return null;
    }

    /**
     * Straight there for a robot with plain wheels, or null if it would have to turn by more than so many radians on the spot before or
     * after that, or if something is in its way. In a narrow lane it may have no room to turn around anywhere, and the lines between the
     * posts don't help it there.
     */
    Rope straight(Pose from, Pose to, double most) {
        double x = ropeX(from), y = ropeY(from), dx = ropeX(to) - x, dy = ropeY(to) - y, inches = Math.sqrt(dx * dx + dy * dy);
        if (inches < STEP) return null;
        double way = Math.atan2(dy, dx), faces = Math.abs(Angles.wrap(way - from.heading)) > Math.PI / 2 ? way + Math.PI : way;
        double turn = Angles.wrap(faces - from.heading), back = Angles.wrap(faces - to.heading);
        if (Math.max(Math.abs(turn), Math.abs(back)) > most) return null;
        if (Math.abs(turn) > NO_TURN && !canTurn(from, turn) || Math.abs(back) > NO_TURN && !canTurn(to, back)) return null;
        double c = Math.cos(faces), s = Math.sin(faces);
        Surroundings.Limits limits = surroundings.new Limits(room, room, ROLLS_AWAY, surroundings.each(from), surroundings.each(to), inches, false);
        for (double on = 0; on <= inches; on += STEP) {
            if (!limits.fits(on, x + on * dx / inches - pivot * c, y + on * dy / inches - pivot * s, c, s, BESIDE)) return null;
        }
        Rope rope = new Rope();
        rope.add(x, y, 0, 0);
        rope.add(x + dx, y + dy, 0, 0);
        rope.pull();
        return rope;
    }

    /** The closest places where a robot that stands there can turn, or where it can have turned before it comes there. */
    private List<Place> places(Pose p, boolean curves) {
        if (plain) {
            double x = ropeX(p), y = ropeY(p);
            List<Place> all = canTurn(x, y) ? new ArrayList<>() : rolls(p, x, y, curves);
            if (!all.isEmpty() || !canTurn(x, y) && !isAway(x, y, reach)) return all;
            Place here = new Place();
            here.x = x;
            here.y = y;
            all.add(here);
            return all;
        }
        List<Place> all = new ArrayList<>();
        Place here = new Place();
        here.x = p.x;
        here.y = p.y;
        if (canTurn(p.x, p.y)) {
            all.add(here);
            return all;
        }
        Surroundings.Limits limits = from(p, AWAY);
        double c = Math.cos(p.heading), s = Math.sin(p.heading), closest = FARTHEST;
        for (int i = 0; i < DIRECTIONS; i++) {
            double way = 2 * Math.PI * i / DIRECTIONS, dx = Math.cos(way), dy = Math.sin(way);
            for (double far = STEP; far <= FARTHEST; far += STEP) {
                double px = p.x + far * dx, py = p.y + far * dy;
                if (limits.lacks(far, px, py, c, s) > TINY) break;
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

    private double bend(double before, double after) {
        return Double.isNaN(before) || Double.isNaN(after) ? 0 : (plain ? STOP : BEND) * (1 - Math.cos(after - before));
    }

    /**
     * The same for a robot that already drives this {@code way}. It first goes on for so many inches, as far as there is room. If it has to
     * turn back there by more than {@code back}, the rope only begins there.
     */
    Rope find(Pose from, double way, double inches, double back, Pose to) {
        Surroundings.Limits limits = from(from, 0);
        double c = Math.cos(from.heading), s = Math.sin(from.heading), dx = Math.cos(way), dy = Math.sin(way), on = 0;
        while (on < inches && limits.lacks(on, from.x + on * dx, from.y + on * dy, c, s) < TINY) on += STEP;
        on = Math.max(0, Math.min(inches, on) - STEP);
        Pose there = new Pose(from.x + on * dx, from.y + on * dy, from.heading);
        Rope rope = find(there, to, false);
        return rope == null || on == 0 || Math.abs(Angles.wrap(rope.firstWay() - way)) > back ? rope : rope.after(from.x, from.y);
    }

    /**
     * The same for a robot with plain wheels that already rolls ahead, or back if {@code way} is -1. It goes on in the same bend until it
     * could stop, as far as there is room. If there isn't enough, it straightens its way.
     *
     * @param inches how many it needs to stop
     * @param bends by how many radians per inch it turns to the left
     */
    Rope roll(Pose from, int way, double inches, double bends, Pose to, boolean curves) {
        Surroundings.Limits limits = from(from, 0);
        List<double[]> line = null;
        Pose there = null;
        double longest = -1;
        for (int i = 0; i < STRAIGHTENS.length && longest < inches; i++) {
            List<double[]> its = new ArrayList<>();
            double x = ropeX(from), y = ropeY(from), h = from.heading, on = 0;
            while (on < inches) {
                double step = Math.min(STEP, inches - on), after = h + STRAIGHTENS[i] * bends * step, c = Math.cos(after), s = Math.sin(after);
                double px = x + way * step * Math.cos((h + after) / 2), py = y + way * step * Math.sin((h + after) / 2);
                if (!limits.fits(on + step, px - pivot * c, py - pivot * s, c, s, BESIDE)) break;
                its.add(new double[] {x, y});
                x = px;
                y = py;
                h = after;
                on = inches - on <= STEP ? inches : on + STEP;
            }
            if (on <= longest) continue;
            longest = on;
            line = its;
            there = new Pose(x - pivot * Math.cos(h), y - pivot * Math.sin(h), h);
        }
        Rope rope = find(there, to, curves);
        if (rope == null) return null;
        if (!line.isEmpty()) rope = rope.after(line);
        rope.moves = true;
        return rope;
    }

    /**
     * The shortest way from one place to another, or null if there is none.
     *
     * @param curves whether a robot with plain wheels may leave a narrow place in a curve. Otherwise it goes straight until it can turn
     */
    Rope find(Pose from, Pose to, boolean curves) {
        Rope straight = plain ? straight(from, to, NO_TURN) : null;
        if (straight != null) return straight;
        List<Place> starts = places(from, curves), ends = places(to, curves);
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
                l.cost = start.turn + start.inches + bend(start.way, l.way) + l.length;
                join(l);
            }
            for (int k = 0; k < ends.size(); k++) { // straight there
                Place end = ends.get(k);
                Line l = line(start, -1, true, end, -1, true);
                if (l == null) continue;
                l.place = start;
                double cost = start.turn + start.inches + bend(start.way, l.way) + l.length + bend(l.way, end.way + Math.PI) + end.inches + end.turn;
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
                double cost = before.cost + turn * around(l.from) + l.length + POST + bend(l.way, l.place.way + Math.PI) + l.place.inches
                        + l.place.turn;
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
        rope.add(ropeX(from), ropeY(from), 0, 0);
        if (start.curve != null) for (double[] on : start.curve) rope.add(on[0], on[1], 0, 0);
        if (start.inches > 0) rope.add(start.x, start.y, 0, 0);
        for (int i = 1; i < way.size(); i++) {
            int post = way.get(i).from;
            rope.add(x[post], y[post], way.get(i).fromLeft ? around(post) : -around(post), thick[post]);
        }
        if (end.inches > 0) rope.add(end.x, end.y, 0, 0);
        if (end.curve != null) for (int i = end.curve.size() - 1; i >= 0; i--) rope.add(end.curve.get(i)[0], end.curve.get(i)[1], 0, 0);
        rope.add(ropeX(to), ropeY(to), 0, 0);
        if (plain) {
            rope.curved = start.curve != null || end.curve != null;
            if (start.inches > 0) rope.first = 1 + (start.curve == null ? 0 : start.curve.size());
            if (end.inches > 0) rope.last = rope.size - 2 - (end.curve == null ? 0 : end.curve.size());
        }
        rope.pull();
        return rope;
    }
}
