package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.path.PathSample;
import io.github.rejatkrishnan.lodestar.season.Game;
import java.util.ArrayList;
import java.util.Arrays;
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

    /** Where no camera looks, the robot goes no faster than so many in/s. */
    public static final double SLOWLY = 25;

    /** It wants to see the floor so many inches in front of the robot. At 60 in/s it takes about so many to notice something and stop. */
    private static final double SEES = 24;

    /** It asks the cameras for so many directions. */
    private static final int DIRECTIONS = 24;

    /** Of the other robots it stays so many inches away. When it has to stop for one, it stops so many inches further away if it can. */
    private static final double ROOM = 2.5, STOPS = 4;

    /** Another robot that is close already may stay as close at first. For each inch from there, it has to have so much more room. */
    private static final double AWAY = 0.3;

    /** Nobody knows what a moving robot does later than so many seconds from now. Until then, it may stray by this share of its way. */
    private static final double SOON = 1.5, STRAYS = 0.15;

    /**
     * The floor of the field in squares, so many inches wide. The robot remembers for so many seconds that it has seen one. The cameras need so
     * many seconds to notice a robot there, and this one asks them where they look every so many seconds.
     */
    private static final double SQUARE = 6, REMEMBERS = 1.5, NOTICED = 0.25, LOOKS = 0.1;

    private static final int SQUARES = (int) Math.ceil(2 * Game.FIELD_WALL / SQUARE);

    /** No robot is closer to a wall than so many inches, from its middle. */
    private static final double AT_WALL = 6;

    /** It asks for the floor up to so many inches in front of the robot. And a robot so many inches further aside than would touch this one. */
    private static final double AHEAD = 60, GRAZES = -2;

    private final double length, width;
    private final double[] inViewSince = new double[SQUARES * SQUARES], seenAt = new double[SQUARES * SQUARES];
    private double lookedAt = Double.NEGATIVE_INFINITY;
    private final double[] fastest = new double[DIRECTIONS + 1];
    private final PathSample at = new PathSample();
    private double[] seconds = new double[0];
    private Traffic.Other inTheWay; // or null
    private List<RobotWatcher> cameras = new ArrayList<>();

    /** Tells when a robot will be where on its way, see {@code PathFollower.comes}. */
    public interface Timetable {
        void comes(double step, double[] seconds);
    }

    /** @param length how long the robot is, in inches, and {@code width} how wide */
    public Lookout(double length, double width) {
        this.length = length;
        this.width = width;
        Arrays.fill(inViewSince, Double.NaN);
        Arrays.fill(seenAt, Double.NEGATIVE_INFINITY);
    }

    /** Remembers which floor the cameras see now. */
    public void looks(Pose here, double now) {
        if (now - lookedAt < LOOKS) return;
        lookedAt = now;
        double c = Math.cos(here.heading), s = Math.sin(here.heading);
        for (int i = 0; i < seenAt.length; i++) {
            double dx = (i % SQUARES + 0.5) * SQUARE - Game.FIELD_WALL - here.x, dy = (i / SQUARES + 0.5) * SQUARE - Game.FIELD_WALL - here.y;
            boolean sees = false;
            for (RobotWatcher w : cameras) sees |= w.sees() && w.canSee(dx * c + dy * s, dy * c - dx * s);
            if (!sees) inViewSince[i] = Double.NaN;
            else if (Double.isNaN(inViewSince[i])) inViewSince[i] = now;
            else if (now - inViewSince[i] >= NOTICED) seenAt[i] = now;
        }
    }

    /** Whether another robot could stand there, and no camera would have seen it. */
    private boolean isUnseen(double x, double y, double now) {
        if (Math.max(Math.abs(x), Math.abs(y)) > Game.FIELD_WALL - AT_WALL) return false;
        int col = (int) ((x + Game.FIELD_WALL) / SQUARE), row = (int) ((y + Game.FIELD_WALL) / SQUARE);
        return now - seenAt[row * SQUARES + col] > REMEMBERS;
    }

    /**
     * How many inches along its path the robot can go until it might run into somebody that no camera has seen.
     *
     * @param from how many inches along the path the robot is now
     */
    public double seen(Path path, double from, double now) {
        for (double on = 0; on < AHEAD; on += SQUARE) {
            path.sample(Math.min(path.length(), from + on), at);
            // Once it is at the end of its path, somebody may still be right in front of it.
            double beyond = Math.max(0, from + on - path.length()), across = Math.abs(at.tx * Math.sin(at.heading) - at.ty * Math.cos(at.heading));
            double along = Math.abs(at.tx * Math.cos(at.heading) + at.ty * Math.sin(at.heading));
            double front = (along * length + across * width) / 2 + Traffic.RADIUS, side = (across * length + along * width) / 2 + Traffic.RADIUS + GRAZES;
            if (beyond > front) break;
            if (on < front) continue;
            for (double to = -1; to <= 1; to += 0.5) {
                double x = at.x + beyond * at.tx - to * side * at.ty, y = at.y + beyond * at.ty + to * side * at.tx;
                if (isUnseen(x, y, now)) return from + on - front;
            }
        }
        return Double.MAX_VALUE;
    }

    /** Asks the cameras where they look now. They may learn that late. Returns false if none of them can see another robot anywhere. */
    public boolean ask(List<RobotWatcher> watchers) {
        double away = Math.hypot(length, width) / 2 + SEES;
        boolean any = false;
        cameras = watchers;
        for (int i = 0; i < DIRECTIONS; i++) {
            double direction = 2 * Math.PI * i / DIRECTIONS;
            boolean sees = false;
            for (RobotWatcher w : watchers) sees |= w.sees() && w.canSee(away * Math.cos(direction), away * Math.sin(direction));
            fastest[i] = sees ? 200 : SLOWLY;
            any |= sees;
        }
        fastest[DIRECTIONS] = fastest[0];
        return any;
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
                double least = room(o, now, seconds[i]) - o.radius(), needs = ROOM + STRAYS * Math.hypot(o.vx, o.vy) * seconds[i];
                if (i == 0) close = least;
                if (least >= Math.min(needs, close + AWAY * i * STEP) - 1e-6) continue;
                first = from + Math.max(0, i - 1) * STEP;
                inTheWay = o;
            }
        }
        return inTheWay == null ? first : Math.max(from, first - STOPS);
    }

    /** Whether the robot that is in the way moves. It may be gone soon. */
    public boolean itMoves() {
        return inTheWay != null && !inTheWay.still();
    }

    /**
     * How far this robot should turn to see the one that is in its way, in radians, so that it notices when that leaves. 0 if a camera sees
     * it already, or none could.
     */
    public double turnsToLook(Pose here) {
        if (inTheWay == null) return 0;
        double dx = inTheWay.x - here.x, dy = inTheWay.y - here.y, away = Math.max(1, Math.hypot(dx, dy) - inTheWay.radius());
        double direction = Math.atan2(dy, dx) - here.heading, least = Math.PI + 1;
        for (int i = 0; i < 2 * DIRECTIONS; i++) {
            double look = Math.PI * i / DIRECTIONS, turn = Angles.wrap(direction - look);
            boolean sees = false;
            for (RobotWatcher w : cameras) sees |= w.sees() && w.canSee(away * Math.cos(look), away * Math.sin(look));
            if (sees && Math.abs(turn) < Math.abs(least)) least = turn;
        }
        return Math.abs(least) > Math.PI || Math.abs(least) < 1.5 * Math.PI / DIRECTIONS ? 0 : least;
    }

    /** Whether nobody is so close to a place that this robot could not stand there. */
    public boolean isFree(Pose place, List<Traffic.Other> others) {
        at.x = place.x;
        at.y = place.y;
        at.heading = place.heading;
        for (Traffic.Other o : others) if (room(o, 0, 0) - o.radius() < ROOM) return false;
        return true;
    }

    /** Inches from the outline of this robot, where it is on its way, to the middle of another one so many seconds from now. */
    private double room(Traffic.Other o, double now, double later) {
        double dx = o.xIn(now, later) - at.x, dy = o.yIn(now, later) - at.y, c = Math.cos(at.heading), s = Math.sin(at.heading);
        double ahead = Math.max(0, Math.abs(dx * c + dy * s) - length / 2), left = Math.max(0, Math.abs(dy * c - dx * s) - width / 2);
        return Math.sqrt(ahead * ahead + left * left);
    }

    /** The others as things to drive around, where they will be when the robot gets to each of them. */
    public List<Obstacle> around(List<Traffic.Other> others, double x, double y, double speed, double now) {
        List<Obstacle> all = new ArrayList<>();
        for (Traffic.Other o : others) {
            double soon = o.still() ? 0 : Math.min(SOON, Math.max(0, Math.hypot(o.x - x, o.y - y) - length) / Math.max(SLOWLY, speed));
            all.add(Obstacle.circle("robot", o.xIn(now, soon), o.yIn(now, soon), o.radius() + ROOM - 1));
        }
        return all;
    }
}
