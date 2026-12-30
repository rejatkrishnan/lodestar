package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.path.PathSample;
import io.github.rejatkrishnan.lodestar.season.Game;
import java.util.ArrayList;
import java.util.List;

/**
 * Looks out for other robots, so that this one doesn't drive into them.
 *
 * <p>It goes along the way that the robot is about to drive, and asks for each place on it: when does the robot get there, and where will the
 * others be by then? The first place where that is too close is where it has to stop. And where no camera can see another robot, this one
 * should go slowly.
 */
public final class Lookout implements Caution {
    /** Inches between two places that it looks at. */
    public static final double STEP = 2;

    /**
     * Where no camera has looked, the robot goes no faster than so many in/s: the first number without a camera. One with a camera turns to look
     * there first. Only what it can't see from where it stands remains: it goes at the second speed where that is right in front of it, and at the
     * third one where it is only beside its way.
     */
    public static final double SLOWLY = 25;
    private static final double CREEPS = 10, SIDES = 40;

    /** It wants to see the floor so many inches in front of the robot. At 60 in/s it takes about so many to notice something and stop. */
    private static final double SEES = 24;

    /** It knows how fast it may go in so many directions. */
    private static final int DIRECTIONS = 24;

    /** Of the other robots it stays so many inches away. When it has to stop for one, it stops so many inches further away if it can. */
    private static final double ROOM = 2.5, STOPS = 4;

    /**
     * Cameras are off by an inch or two, so its goal may look so much too close to somebody. From where it has less than its usual room there, it
     * goes no faster than so many in/s.
     */
    private static final double AT_GOAL = -1.5;
    public static final double GENTLY = 5;

    /** Another robot that is close already may stay as close at first. For each inch from there, it has to have so much more room. */
    private static final double AWAY = 0.3;

    /** Nobody knows what a moving robot does later than so many seconds from now. Until then, it may stray by this share of its way. */
    private static final double SOON = 1.5, STRAYS = 0.15;

    /** No robot is closer to a wall than so many inches, from its middle. */
    private static final double AT_WALL = 6;

    /**
     * A robot so many inches further aside than would touch this one doesn't count. Nobody stands closer beside this one than that, give or take
     * the second number.
     */
    private static final double GRAZES = -2, BESIDE = 1.5;

    /**
     * The floor that the robot needs next, as rows of points across its way: how many rows, inches between them, and points in each. The robot
     * looks at those before it goes on that are so close.
     */
    private static final int ROWS = 11, POINTS = 5;
    private static final double ROW = 6, SOON_THERE = 26;

    /**
     * What it costs to go over a row that no camera has seen, in seconds. If that isn't only at the side, it is better to look there first. A
     * turn on the spot takes so many seconds, and so many more for each radian.
     */
    private static final double SIDE = 0.45, MIDDLE = 1.5, LOOKS = 0.45, TURNS = 0.2;

    /** It can turn to one of so many headings to look. */
    private static final int HEADINGS = 48;

    /** It tries one after the other, so many radians apart, for as long as the robot has room to turn. */
    public static final double EACH_HEADING = 2 * Math.PI / HEADINGS;

    private final double length, width;
    private final SeenFloor floor;
    private final double[] fastest = new double[DIRECTIONS + 1];
    private final PathSample at = new PathSample();
    private double[] seconds = new double[0];
    private Traffic.Other inTheWay; // or null
    private double tight = Double.MAX_VALUE; // from so many inches along the path on, somebody stands close to the goal
    private int rows;
    private final double[] rowAt = new double[ROWS], pointX = new double[ROWS * POINTS], pointY = new double[ROWS * POINTS];
    private final boolean[] unseen = new boolean[ROWS * POINTS];

    /** Tells when a robot will be where on its way, see {@code PathFollower.comes}. */
    public interface Timetable {
        void comes(double step, double[] seconds);
    }

    /** Tells whether the robot can turn so far on the spot, in radians, without touching anything. */
    public interface Room {
        boolean toTurn(double turn);
    }

    /**
     * @param length how long the robot is, in inches, and {@code width} how wide
     * @param floor knows where the cameras have looked
     */
    public Lookout(double length, double width, SeenFloor floor) {
        this.length = length;
        this.width = width;
        this.floor = floor;
    }

    /** How fast the robot may go where no camera has looked, in in/s. */
    public double slowly() {
        return !floor.sees() ? SLOWLY : isBlind() ? CREEPS : SIDES;
    }

    /**
     * How many inches along its path the robot can go until it might run into somebody that no camera has seen.
     *
     * @param from how many inches along the path the robot is now
     */
    public double seen(Path path, double from, Pose here, double now) {
        rows = 0;
        double first = Double.MAX_VALUE;
        for (int row = 0; row < ROWS; row++) {
            double on = row * ROW;
            path.sample(Math.min(path.length(), from + on), at);
            // Once it is at the end of its path, somebody may still be right in front of it.
            double beyond = Math.max(0, from + on - path.length()), across = Math.abs(at.tx * Math.sin(at.heading) - at.ty * Math.cos(at.heading));
            double along = Math.abs(at.tx * Math.cos(at.heading) + at.ty * Math.sin(at.heading));
            double front = (along * length + across * width) / 2 + Traffic.RADIUS;
            double side = (across * length + along * width) / 2 + Traffic.RADIUS + GRAZES;
            if (beyond > front) break;
            rowAt[rows] = Math.max(0, on - front);
            for (int i = 0; i < POINTS; i++) {
                double to = side * (2.0 * i / (POINTS - 1) - 1);
                double x = at.x + beyond * at.tx - to * at.ty, y = at.y + beyond * at.ty + to * at.tx;
                int point = rows * POINTS + i;
                pointX[point] = x;
                pointY[point] = y;
                unseen[point] = floor.isUnseen(x, y, now) && canStand(x, y, here);
                if (unseen[point]) first = Math.min(first, from + rowAt[rows]);
            }
            rows++;
        }
        return first;
    }

    /** Whether another robot could stand at a place, next to the walls and to this robot. */
    private boolean canStand(double x, double y, Pose here) {
        if (Math.max(Math.abs(x), Math.abs(y)) > Game.FIELD_WALL - AT_WALL) return false;
        double dx = x - here.x, dy = y - here.y, c = Math.cos(here.heading), s = Math.sin(here.heading);
        return outside(dx * c + dy * s, dy * c - dx * s) > Traffic.RADIUS + GRAZES + BESIDE;
    }

    /** How many inches a point is away from the outline of this robot. */
    private double outside(double ahead, double left) {
        double a = Math.max(0, Math.abs(ahead) - length / 2), l = Math.max(0, Math.abs(left) - width / 2);
        return Math.sqrt(a * a + l * l);
    }

    /** Whether {@link #seen} has found floor right in front of the robot that no camera has seen, and not only at the side. */
    public boolean isBlind() {
        return seenAhead() < SOON_THERE;
    }

    /**
     * How many inches the robot can go from here until it might run into somebody right in front of it that no camera has seen. Whoever stands
     * at the side of its way doesn't count here. It is what {@link #seen} has found out.
     */
    public double seenAhead() {
        for (int row = 0; row < rows; row++) {
            for (int i = 1; i < POINTS - 1; i++) if (unseen[row * POINTS + i]) return rowAt[row];
        }
        return Double.MAX_VALUE;
    }

    /**
     * How far the robot should turn on the spot before it goes on, in radians, so that a camera sees the floor that {@link #seen} has found. 0 if
     * it is quicker to go on slowly.
     */
    public double turnsToSee(Pose here, Room room) {
        double least = floor.sees() ? unseenFrom(here, 0) : 0, best = 0;
        if (least == 0) return 0;
        for (int side = -1; side <= 1; side += 2) {
            for (int i = 1; i <= HEADINGS / 2; i++) {
                double turn = side * i * EACH_HEADING, takes = LOOKS + TURNS * Math.abs(turn);
                if (takes >= least || !room.toTurn(turn)) break;
                takes += unseenFrom(here, turn);
                if (takes >= least) continue;
                least = takes;
                best = turn;
            }
        }
        return best;
    }

    /** Whether the robot will soon see more of the floor right in front of it if it stays where it is. */
    public boolean seesMoreSoon(Pose here) {
        for (int row = 0; row < rows && rowAt[row] < SOON_THERE; row++) {
            for (int i = 1; i < POINTS - 1; i++) {
                int point = row * POINTS + i;
                if (unseen[point] && floor.wouldSee(pointX[point], pointY[point], here, here.heading)) return true;
            }
        }
        return false;
    }

    /** What it costs to go over the floor that no camera would have seen by then, in seconds, if the robot turned so far. */
    private double unseenFrom(Pose here, double turn) {
        double all = 0;
        for (int row = 0; row < rows && rowAt[row] < SOON_THERE; row++) {
            double its = 0;
            for (int i = 0; i < POINTS; i++) {
                int point = row * POINTS + i;
                if (!unseen[point] || floor.wouldSee(pointX[point], pointY[point], here, here.heading + turn)) continue;
                its = Math.max(its, i == 0 || i == POINTS - 1 ? SIDE : MIDDLE);
            }
            all += its;
        }
        return all;
    }

    /** Asks where the cameras look now. They may learn that late. */
    public void ask() {
        double away = Math.sqrt(length * length + width * width) / 2 + SEES;
        for (int i = 0; i <= DIRECTIONS; i++) fastest[i] = floor.looksAt(away, 0, -2 * Math.PI * i / DIRECTIONS) ? 200 : SLOWLY;
    }

    @Override
    public double fastest(double direction) {
        double turns = direction / (2 * Math.PI), i = DIRECTIONS * (turns - Math.floor(turns));
        int before = Math.min(DIRECTIONS - 1, (int) i);
        return fastest[before] + (fastest[before + 1] - fastest[before]) * (i - before);
    }

    /**
     * How many inches along its path the robot can go until it comes too close to another robot. When that is the whole way or more, nobody is
     * in the way.
     *
     * @param from how many inches along the path the robot is now
     */
    public double free(Path path, double from, Timetable when, List<Traffic.Other> others, double now) {
        inTheWay = null;
        tight = Double.MAX_VALUE;
        if (others.isEmpty()) return Double.MAX_VALUE;
        int n = (int) Math.ceil((path.length() - from) / STEP) + 1;
        if (n < 1) return Double.MAX_VALUE;
        if (seconds.length != n) seconds = new double[n];
        when.comes(STEP, seconds);
        double first = Double.MAX_VALUE;
        for (Traffic.Other o : others) {
            double close = Double.NaN;
            for (int i = 0; i < n && from + i * STEP < first; i++) {
                if (!o.still() && seconds[i] > SOON) break;
                path.sample(Math.min(path.length(), from + i * STEP), at);
                double strays = STRAYS * Math.hypot(o.vx, o.vy) * seconds[i], least = room(o, now, seconds[i]) - o.radius() - strays;
                double needs = Math.min(ROOM, AT_GOAL + AWAY * Math.max(0, path.length() - from - i * STEP));
                if (i == 0) close = least;
                if (least >= Math.min(needs, close + AWAY * i * STEP) - 1e-6) {
                    if (needs < ROOM && least < ROOM) tight = Math.min(tight, from + Math.max(0, i - 1) * STEP);
                    continue;
                }
                first = from + Math.max(0, i - 1) * STEP;
                inTheWay = o;
            }
        }
        return inTheWay == null ? first : Math.max(from, first - STOPS);
    }

    /**
     * From so many inches along the path on, somebody stands so close to the goal that the robot should only go {@link #GENTLY}, as
     * {@link #free} has found. {@code Double.MAX_VALUE} if nobody does.
     */
    public double tight() {
        return tight;
    }

    /** For how many seconds the robot that is in the way has been standing there, or 0 if it moves. */
    public double standsFor(double now) {
        return inTheWay == null ? 0 : inTheWay.standsFor(now);
    }

    /** Whether the robot that is in the way moves. It may be gone soon. */
    public boolean itMoves() {
        return inTheWay != null && !inTheWay.still();
    }

    /**
     * How far this robot should turn to see the one that is in its way, in radians, so that it notices when that leaves. 0 if a camera sees
     * it already, or if none could.
     */
    public double turnsToLook(Pose here, Room room) {
        if (inTheWay == null) return 0;
        double dx = inTheWay.x - here.x, dy = inTheWay.y - here.y, best = 0;
        if (floor.looksAt(dx, dy, here.heading)) return 0;
        for (int side = -1; side <= 1; side += 2) {
            for (int i = 1; i <= HEADINGS / 2; i++) {
                double turn = side * i * EACH_HEADING;
                if (best != 0 && Math.abs(turn) >= Math.abs(best) || !room.toTurn(turn)) break;
                if (!floor.looksAt(dx, dy, here.heading + turn)) continue;
                best = turn;
                break;
            }
        }
        return best;
    }

    /** Whether nobody is so close to a place that this robot could not turn to it. */
    public boolean isFree(Pose place, List<Traffic.Other> others) {
        return isFree(place, others, ROOM);
    }

    /** Whether nobody is so close to a place that this robot could not stand there. */
    public boolean isFreeGoal(Pose place, List<Traffic.Other> others) {
        return isFree(place, others, AT_GOAL);
    }

    private boolean isFree(Pose place, List<Traffic.Other> others, double room) {
        at.x = place.x;
        at.y = place.y;
        at.heading = place.heading;
        for (Traffic.Other o : others) if (room(o, 0, 0) - o.radius() < room) return false;
        return true;
    }

    /** Inches from the outline of this robot, where it is on its way, to the middle of another one so many seconds from now. */
    private double room(Traffic.Other o, double now, double later) {
        double dx = o.xIn(now, later) - at.x, dy = o.yIn(now, later) - at.y, c = Math.cos(at.heading), s = Math.sin(at.heading);
        return outside(dx * c + dy * s, dy * c - dx * s);
    }

    /**
     * The others as things to drive around, where they will be when the robot gets to each of them.
     *
     * @param more stay so many inches further away than the robot has to, so that it doesn't stop because somebody seems to be an inch closer
     */
    public List<Obstacle> around(List<Traffic.Other> others, double x, double y, double speed, double now, double more) {
        List<Obstacle> all = new ArrayList<>();
        for (Traffic.Other o : others) {
            double soon = o.still() ? 0 : Math.min(SOON, Math.max(0, Math.hypot(o.x - x, o.y - y) - length) / Math.max(SLOWLY, speed));
            all.add(Obstacle.circle("robot", o.xIn(now, soon), o.yIn(now, soon), o.radius() + ROOM - 1 + more));
        }
        return all;
    }
}
