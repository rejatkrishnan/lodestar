package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Angles;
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

    /** Where a camera has looked a few seconds ago, probably nobody has got to since then. So the robot goes there without looking, but slower. */
    private static final double PROBABLY_FREE = 30;

    /** It brakes with so many in/s^2 for a place from where on it has to be slower. */
    private static final double BRAKES = 120;

    /** It wants to see the floor so many inches in front of the robot. At 60 in/s it takes about so many to notice something and stop. */
    private static final double SEES = 24;

    /** It knows how fast it may go in so many directions. */
    private static final int DIRECTIONS = 24;

    /** Of the other robots it stays so many inches away. When it has to stop for one, it stops so many inches further away if it can. */
    public static final double ROOM = 2.5;
    private static final double STOPS = 4;

    /**
     * Cameras are off by an inch or two, so its goal may look so much too close to somebody. From where it has less than its usual room there, it
     * goes no faster than so many in/s.
     */
    private static final double AT_GOAL = -1.5, ROOMY = 1;
    public static final double GENTLY = 5;

    /**
     * Another robot that is close already may stay as close at first. For each inch from there, it has to have so much more room. One with
     * plain wheels can't go to the side to get away from it. So that only begins after its own length, and until then the other one may even
     * get closer by the second number, in inches.
     */
    private static final double AWAY = 0.3, HARDLY = 0.4;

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

    /**
     * Whoever no camera has seen for so many seconds may have left. That is worth a look if it is no further than so many inches from the straight
     * line to the goal.
     */
    private static final double MAY_BE_GONE = 0.5, NEAR_THE_WAY = 32;

    /**
     * While a robot with plain wheels turns on the spot, its corners swing past the others. They stay so many inches away, or as close as they were
     * before. Once it turns, it only stops if they would really touch. It looks each so many radians, and such a turn takes about so many seconds.
     */
    private static final double SWINGS = 1.2, WOULD_TOUCH = -0.5, TURNS_BY = Math.toRadians(5), TURNS_FOR = 0.4;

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
    private final double[] unseenFor = new double[ROWS * POINTS]; // in seconds
    private final boolean[] backward = new boolean[ROWS];
    private double slowly;
    private boolean plain;
    private double pivot; // the point that it turns around is so many inches in front of its middle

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

    /**
     * This robot has plain wheels, so it can't turn to look somewhere while it drives somewhere else. But its front already points where it
     * drives, and in a bend it sees more with each inch. So it only gets slower for what is close.
     *
     * @param pivot how many inches in front of its middle the point is that it turns around, negative if it is behind it
     */
    public Lookout onPlainWheels(double pivot) {
        plain = true;
        this.pivot = pivot;
        return this;
    }

    /** How fast the robot may go from the place on that {@link #seen} has found, in in/s. */
    public double slowly() {
        return slowly;
    }

    /**
     * How many inches along its path the robot can go until it has to be slower, because it might run into somebody that no camera has seen.
     *
     * @param from how many inches along the path the robot is now
     */
    public double seen(Path path, double from, Pose here, double now) {
        rows = 0;
        double unknown = Double.MAX_VALUE, old = Double.MAX_VALUE;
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
            backward[rows] = at.tx * Math.cos(at.heading) + at.ty * Math.sin(at.heading) < 0;
            for (int i = 0; i < POINTS; i++) {
                double to = side * (2.0 * i / (POINTS - 1) - 1);
                double x = at.x + beyond * at.tx - to * at.ty, y = at.y + beyond * at.ty + to * at.tx;
                int point = rows * POINTS + i;
                pointX[point] = x;
                pointY[point] = y;
                unseenFor[point] = canStand(x, y, here) ? floor.unseenFor(x, y, now) : 0;
                if (isUnknown(point)) unknown = Math.min(unknown, from + rowAt[rows]);
                else if (unseenFor[point] > SeenFloor.SURELY && isInTheMiddle(i)) old = Math.min(old, from + rowAt[rows]);
            }
            rows++;
        }
        if (plain) return seenOnPlainWheels(from);
        slowly = !floor.sees() ? SLOWLY : isBlind() ? CREEPS : SIDES;
        if (mayGo(from, old, PROBABLY_FREE) >= mayGo(from, unknown, slowly)) return unknown;
        slowly = PROBABLY_FREE;
        return old;
    }

    /** Each place has its own speed, and the one for which the robot has to be slowest now counts. */
    private double seenOnPlainWheels(double from) {
        double unknown = Double.MAX_VALUE, least = Double.MAX_VALUE;
        slowly = SLOWLY;
        for (int row = 0; row < rows; row++) {
            for (int i = 0; i < POINTS; i++) {
                int point = row * POINTS + i;
                double speed;
                if (isUnknown(point)) speed = !floor.sees() || isInTheMiddle(i) && backward[row] ? SLOWLY : isInTheMiddle(i) ? CREEPS : SIDES;
                else if (unseenFor[point] > SeenFloor.SURELY && isInTheMiddle(i)) speed = PROBABLY_FREE;
                else continue;
                double may = mayGo(from, from + rowAt[row], speed);
                if (may >= least) continue;
                least = may;
                unknown = from + rowAt[row];
                slowly = speed;
            }
        }
        return unknown;
    }

    /** How fast it may go here if it has to be slower from another place on. */
    private static double mayGo(double from, double there, double slower) {
        return there == Double.MAX_VALUE ? there : Math.sqrt(slower * slower + 2 * BRAKES * (there - from));
    }

    /** Whether anybody may be at one of these points, for all that the cameras know. Without a camera, the robot is careful sooner. */
    private boolean isUnknown(int point) {
        return unseenFor[point] > (floor.sees() ? SeenFloor.PROBABLY : SeenFloor.SURELY);
    }

    /** Whether somebody at this point of a row would be right in front of the robot, and not only beside its way. */
    private static boolean isInTheMiddle(int i) {
        return i > 0 && i < POINTS - 1;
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

    /** Whether a camera has seen in the last seconds that nobody stands at a place. The robot may be there already with a part of itself. */
    public boolean knows(Pose place, Pose here, double now) {
        double c = Math.cos(place.heading), s = Math.sin(place.heading);
        for (int ahead = -1; ahead <= 1; ahead++) {
            for (int left = -1; left <= 1; left++) {
                double x = place.x + (ahead * c * length - left * s * width) / 2, y = place.y + (ahead * s * length + left * c * width) / 2;
                if (canStand(x, y, here) && floor.unseenFor(x, y, now) > SeenFloor.PROBABLY) return false;
            }
        }
        return true;
    }

    /** Whether {@link #seen} has found floor right in front of the robot where anybody may be, and not only at the side. */
    public boolean isBlind() {
        return seenAhead(floor.sees() ? SeenFloor.PROBABLY : SeenFloor.SURELY) < SOON_THERE;
    }

    /**
     * How many inches the robot can go from here until it might run into somebody right in front of it that no camera has seen. Whoever stands
     * at the side of its way doesn't count here. It is what {@link #seen} has found out.
     */
    public double seenAhead() {
        return seenAhead(SeenFloor.SURELY);
    }

    /** The same if it only counts once no camera has looked there for so many seconds. */
    private double seenAhead(double seconds) {
        for (int row = 0; row < rows; row++) {
            for (int i = 0; i < POINTS; i++) if (isInTheMiddle(i) && unseenFor[row * POINTS + i] > seconds) return rowAt[row];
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
            for (int i = 0; i < POINTS; i++) {
                int point = row * POINTS + i;
                if (isInTheMiddle(i) && isUnknown(point) && floor.wouldSee(pointX[point], pointY[point], here, here.heading)) return true;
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
                if (!isUnknown(point) || floor.wouldSee(pointX[point], pointY[point], here, here.heading + turn)) continue;
                its = Math.max(its, isInTheMiddle(i) ? MIDDLE : SIDE);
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
     * @param from how many inches along the path the robot is now, and {@code here} where that is
     */
    public double free(Path path, double from, Pose here, Timetable when, List<Traffic.Other> others, double now) {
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
                // A robot with plain wheels can't get away to the side. So it first drives straight on until it is past them.
                double atLeast = plain ? close - HARDLY + AWAY * Math.max(0, i * STEP - length) : close + AWAY * i * STEP;
                if (least >= Math.min(needs, atLeast) - 1e-6) {
                    if (needs < ROOM && least < ROOM) tight = Math.min(tight, from + Math.max(0, i - 1) * STEP);
                    continue;
                }
                first = from + Math.max(0, i - 1) * STEP;
                inTheWay = o;
            }
            double turns = plain && path.rolls() ? untilItTurns(path, from, here, o, now, first) : first;
            if (turns == first) continue;
            first = turns;
            inTheWay = o;
        }
        return inTheWay == null ? first : Math.max(from, first - STOPS);
    }

    /** How many inches along its path the robot with plain wheels can go until it has to turn on the spot where somebody is too close for that. */
    private double untilItTurns(Path path, double from, Pose here, Traffic.Other o, double now, double first) {
        List<Path> legs = path.legs();
        double on = 0;
        for (int k = 0; k <= legs.size() && on < first; k++) {
            boolean turnsNow = Math.abs(on - from) < 0.1;
            if (on > from || turnsNow) {
                Pose before = turnsNow ? here : k == 0 ? path.start() : legs.get(k - 1).end();
                double to = k == legs.size() ? path.end().heading : legs.get(k).start().heading;
                double later = seconds[Math.max(0, Math.min(seconds.length - 1, (int) ((on - from) / STEP)))];
                if (!turnsPast(o, before, Angles.wrap(to - before.heading), now, later, turnsNow ? WOULD_TOUCH : SWINGS)) return on;
            }
            if (k < legs.size()) on += legs.get(k).length();
        }
        return first;
    }

    /** Whether the robot with plain wheels can turn so far from where it is now, and its corners don't touch anybody. */
    public boolean canTurn(Pose here, double turn, List<Traffic.Other> others, double now) {
        for (Traffic.Other o : others) if (!turnsPast(o, here, turn, now, 0, WOULD_TOUCH)) return false;
        return true;
    }

    /** The same for one of the others, if the robot turns there so many seconds from now. */
    private boolean turnsPast(Traffic.Other o, Pose from, double turn, double now, double later, double least) {
        if (!o.still() && later > SOON) return true;
        double x = from.x + pivot * Math.cos(from.heading), y = from.y + pivot * Math.sin(from.heading), strays = STRAYS * Math.hypot(o.vx, o.vy);
        int steps = (int) Math.ceil(Math.abs(turn) / TURNS_BY);
        double before = swings(o, x, y, from.heading, now, later) - strays * later;
        double after = swings(o, x, y, from.heading + turn, now, later + TURNS_FOR);
        double needs = Math.min(least, Math.min(before, after)) - 1e-6;
        for (int i = 1; i < steps; i++) {
            double t = later + TURNS_FOR * i / steps;
            if (swings(o, x, y, from.heading + turn * i / steps, now, t) - strays * t < needs) {
                return false;
            }
        }
        return true;
    }

    /** How many inches are left to somebody once the robot has turned around this point to a heading. */
    private double swings(Traffic.Other o, double x, double y, double heading, double now, double later) {
        at.x = x - pivot * Math.cos(heading);
        at.y = y - pivot * Math.sin(heading);
        at.heading = heading;
        return room(o, now, later) - o.radius();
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
        return inTheWay == null ? 0 : turnsTo(inTheWay, here, room);
    }

    /**
     * The same for whoever between here and the goal no camera has seen for the longest time. That one may be why there is no way past the one in
     * front of this robot, and it may have left long ago.
     */
    public double turnsToCheck(Pose here, Pose goal, List<Traffic.Other> others, Room room) {
        double best = 0, longest = MAY_BE_GONE;
        for (Traffic.Other o : others) {
            if (o.age() < longest || beside(here, goal, o) > NEAR_THE_WAY) continue;
            double turn = turnsTo(o, here, room);
            if (turn == 0) continue;
            best = turn;
            longest = o.age();
        }
        return best;
    }

    /** How many inches somebody is away from the straight line between two places. */
    private static double beside(Pose from, Pose to, Traffic.Other o) {
        double dx = to.x - from.x, dy = to.y - from.y, ox = o.x - from.x, oy = o.y - from.y, square = dx * dx + dy * dy;
        double share = square < 1 ? 0 : Math.max(0, Math.min(1, (ox * dx + oy * dy) / square));
        return Math.hypot(ox - share * dx, oy - share * dy);
    }

    private double turnsTo(Traffic.Other other, Pose here, Room room) {
        double dx = other.x - here.x, dy = other.y - here.y, best = 0;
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

    /**
     * Whether nobody is so close to a place that a robot with plain wheels might touch them when it turns there, even if they stand an inch
     * nearer.
     */
    public boolean isRoomyGoal(Pose place, List<Traffic.Other> others) {
        return isFree(place, others, ROOMY);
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
