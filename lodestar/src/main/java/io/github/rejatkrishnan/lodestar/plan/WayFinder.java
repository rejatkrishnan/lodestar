package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.control.DriveModel;
import io.github.rejatkrishnan.lodestar.control.Tuning;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Rounding;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.path.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * Finds a quick way for the robot from one place to another, around everything that stands on the field.
 *
 * <p>It begins with the shortest way that leaves the robot enough room to turn anywhere. That is a rope, pulled tight around everything, see
 * {@link Net}. Then {@link Turning} works out how the robot should face on the way. When it passes a corner with one of its flat sides, and
 * not with one of its own corners, it can come closer. So the rope is pulled a little closer there, and everything is worked out once more.
 * At the end, it goes along the whole way and makes sure that no part of the robot comes too close to anything.
 */
public final class WayFinder {
    /** The robot stays so many inches away from everything. Where it can't, it tries it with the next number. */
    private static final double[] ROOMS = {2, 1, 0.3};

    /** The last net is for gaps through which the robot only fits if it doesn't turn. It takes them if any other way is so much longer. */
    private static final int NARROW = ROOMS.length, NETS = NARROW + 1;
    private static final double DETOUR = 20;

    /**
     * The bends of the rope get rounded over so many inches to both sides. Where that comes too close, it tries the next number. With the
     * last one, the rope stays where it is, and that is so far away from everything that the robot fits there however it faces.
     */
    private static final double[] ROUNDED = {8, 3, 2};

    /** How the robot turns gets rounded over so many inches. */
    private static final double TURNS_ROUNDED = 8;

    /** The points of a way are about so many inches apart. */
    private static final double STEP = 1;

    /** It pulls the rope closer at most so many times, and each time by this share of the room that is left. */
    private static final int TIMES = 3;
    private static final double SHARE = 0.8;

    /**
     * Next to its start and its goal, the robot may be closer to something. It has so much more room for each inch from there, and it may
     * miss that by so many inches. If there is no other way through a gap, by so many.
     */
    private static final double AWAY = 0.3, MISSES = 0.4, JUST_FITS = 0.9;

    /** When the goal is so many inches inside of something, that is not a small mistake any more. */
    private static final double INSIDE = 3;

    /** From so many inches away, the robot goes straight to its goal if nothing is in between. */
    private static final double NEXT_TO = 8;

    /**
     * A robot that already drives can't turn off at once. If it needs more than so many inches to stop, its way first goes on to where it
     * could, or as far as there is room. When it has to turn off by more than the second number there, it stops there first.
     */
    private static final double ROLLS = 1, BACK = Math.toRadians(45);

    /** When the robot has to turn by more than this, it may be quicker to turn the other way around. */
    private static final double BIG = Math.toRadians(120);

    /** With this share of its strength it stops turning. */
    private static final double STOPS_TURNING = 0.7;

    /**
     * What {@link Turning} finds is only for choosing between ways. The real thing takes so many times as long, and so many seconds more to get
     * going and to stop. On average, that is 0.06 seconds off. A turn on the spot takes the last number of seconds to end.
     */
    private static final double LONGER = 1.04, BEGINS = 0.36, ENDS = 0.1;

    /** Paths are planned with this share of the hardest push that the robot may get. */
    private static final double PLANNED = 0.7;

    private final double length, width, wall;
    private final List<Obstacle> things, offLimits;
    private final boolean exact; // whether everything stands just where the list says
    private final Caution caution; // or null
    private final Net[] nets;
    private WayFinder anywhere; // the same if nothing was off limits

    /**
     * @param length how long the robot is, in inches, and {@code width} how wide
     * @param wall inches from the middle of the field to its walls
     * @param things what stands on the field
     * @param offLimits where the robot has no business, such as the other alliance's side. It only goes there if it starts there already, or
     *     if somebody sends it there
     */
    public WayFinder(double length, double width, double wall, List<Obstacle> things, List<Obstacle> offLimits) {
        this(length, width, wall, things, offLimits, true, null, new Net[NETS]);
    }

    private WayFinder(double length, double width, double wall, List<Obstacle> things, List<Obstacle> offLimits, boolean exact, Caution caution,
            Net[] nets) {
        this.length = length;
        this.width = width;
        this.wall = wall;
        this.things = new ArrayList<>(things);
        this.offLimits = new ArrayList<>(offLimits);
        this.exact = exact;
        this.caution = caution;
        this.nets = nets;
    }

    /** Works out all the lines between the things on the field ahead of time. That takes a few milliseconds on a Control Hub. */
    public void getReady() {
        net(0);
        net(NARROW);
    }

    /**
     * Finds the ways for a robot that has to go around these things, too. Nobody knows exactly where they are. So it only passes through a
     * narrow gap if there is no other way.
     */
    public WayFinder besides(List<Obstacle> others) {
        List<Obstacle> all = new ArrayList<>(things);
        all.addAll(others);
        return new WayFinder(length, width, wall, all, offLimits, false, caution, new Net[NETS]);
    }

    /** Finds ways for a robot that may only go as fast as this says. It turns so that it may go faster if that is worth it. */
    public WayFinder with(Caution its) {
        return new WayFinder(length, width, wall, things, offLimits, exact, its, nets);
    }

    private Net net(int i) {
        if (nets[i] != null) return nets[i];
        List<Obstacle> all = new ArrayList<>(things);
        all.addAll(offLimits);
        return nets[i] = new Net(length, width, i == NARROW, i == NARROW ? ROOMS[1] : ROOMS[i], wall, all);
    }

    /** Who finds the way: if the robot is already where it has no business, or somebody sends it there, nothing is off limits. */
    private WayFinder between(Pose from, Pose to) {
        for (Obstacle o : offLimits) {
            if (o.distanceTo(from.x, from.y) > 0 && o.distanceTo(to.x, to.y) > 0) continue;
            if (anywhere == null) anywhere = new WayFinder(length, width, wall, things, Collections.emptyList(), exact, caution, new Net[NETS]);
            return anywhere;
        }
        return this;
    }

    /**
     * The way from one place to another, or null if there is none. There also is none to where the robot already is, see {@link #isNextTo}.
     *
     * @param velocity how the robot already moves, as it sees that itself: ahead, to the left and turning
     * @param volts what the battery gives
     */
    public Path find(Pose from, Twist velocity, Pose to, DriveModel model, Tuning tuning, double volts) {
        return whatIsAt(to) != null ? null : between(from, to).new Search(from, velocity, to, model, tuning, volts).find();
    }

    /**
     * About how many seconds the robot needs from one place, where it stands, to another one, or infinity if there is no way. This takes much
     * less time than to find the way.
     */
    public double seconds(Pose from, Pose to, DriveModel model, Tuning tuning, double volts) {
        if (whatIsAt(to) != null) return Double.POSITIVE_INFINITY;
        return between(from, to).new Search(from, Twist.ZERO, to, model, tuning, volts).seconds();
    }

    private final class Search {
        private final Pose start, to;
        private final double speed, way, rolls, turns;
        private final Turning turning;
        private final Rope[] ropes = new Rope[NETS];
        private final boolean[] looked = new boolean[NETS];

        Search(Pose from, Twist velocity, Pose to, DriveModel model, Tuning tuning, double volts) {
            double grip = Math.min(tuning.grip * Math.min(model.maxBrakeX, model.maxBrakeY), PLANNED * tuning.hardestPush());
            turns = STOPS_TURNING * model.maxAccelW;
            start = new Pose(from.x, from.y, from.heading + velocity.omega * Math.abs(velocity.omega) / (2 * turns));
            this.to = to;
            speed = Math.hypot(velocity.vx, velocity.vy);
            way = from.heading + Math.atan2(velocity.vy, velocity.vx);
            rolls = speed * speed / (2 * grip);
            turning = new Turning(model, volts, grip, caution);
        }

        Path find() {
            Rope wide = null;
            for (int i = 0; i < NARROW && wide == null; i++) wide = rope(i);
            Rope gap = rope(NARROW);
            boolean worthIt = exact && gap != null && (wide == null || gap.length < wide.length - DETOUR);
            Path found = worthIt ? quick(NARROW, MISSES) : null;
            for (int i = 0; i < NARROW && found == null; i++) found = quick(i, MISSES);
            for (int i = 0; i < NARROW && found == null; i++) found = withStop(i);
            return found != null ? found : quick(NARROW, JUST_FITS);
        }

        /** About how many seconds the way takes. */
        double seconds() {
            Rope rope = null;
            for (int i = 0; i < NETS && rope == null; i++) rope = rope(i);
            if (rope == null) return Double.POSITIVE_INFINITY;
            double turn = Angles.wrap(to.heading - start.heading);
            if (rope.length < STEP) return ENDS + 2 * Math.sqrt(Math.abs(turn) / turns);
            Net net = net(0);
            Points points = new Points(rope.copy(), ROUNDED[0]);
            Limits limits = new Limits(net, 0, start, to, points.length());
            turning.plan(points.x, points.y, points.s, start.heading, turn, speed, net, limits);
            return BEGINS + LONGER * turning.seconds;
        }

        /** The shortest way in one of the nets, or null. */
        private Rope rope(int i) {
            if (!looked[i]) ropes[i] = rolls > ROLLS ? net(i).find(start, way, rolls, BACK, to) : net(i).find(start, to);
            looked[i] = true;
            return ropes[i];
        }

        /** A way without a stop, or null if the robot would come too close to something. */
        private Path quick(int i, double misses) {
            Rope tight = rope(i);
            if (tight == null || tight.length < STEP) return null;
            Net net = net(i);
            double turn = Angles.wrap(to.heading - start.heading), soonest = Double.MAX_VALUE;
            Points best = null;
            for (int k = 0; k < ROUNDED.length && best == null; k++) {
                boolean stays = k + 1 == ROUNDED.length;
                double wish = stays ? net.room : Math.max(net.room, ROOMS[0]); // also where it is narrow, it leaves as much room as it can
                for (int way = Math.abs(turn) > BIG ? 1 : 0; way >= 0; way--) {
                    double turns = turn - way * Math.signum(turn) * 2 * Math.PI;
                    Rope rope = tight.copy();
                    for (int round = stays ? TIMES : 1; round <= TIMES; round++) {
                        Points points = new Points(rope, ROUNDED[k]);
                        Limits limits = new Limits(net, wish, start, to, points.length());
                        points.headings = turning.plan(points.x, points.y, points.s, start.heading, turns, speed, net, limits);
                        Rounding.round(points.headings, points.steps(TURNS_ROUNDED));
                        if (turning.seconds < soonest && points.fits(limits, net.room, misses)) {
                            best = points;
                            soonest = turning.seconds;
                        }
                        if (round < TIMES) pullCloser(rope, points, wish);
                    }
                }
            }
            return best == null ? null : best.path(caution);
        }

        /** Next to a wall there may be no room to turn on the way. Then the robot stops where it can, and turns there. */
        private Path withStop(int i) {
            Rope rope = rope(i);
            for (int bend = 1; rope != null && bend + 1 < rope.size; bend++) {
                if (rope.round[bend] != 0 || !net(i).canTurn(rope.x[bend], rope.y[bend])) continue;
                Pose stop = new Pose(rope.x[bend], rope.y[bend], start.heading);
                Path first = facingOneWay(net(i), rope.part(0, bend), start, stop);
                Path second = first == null ? null : facingOneWay(net(i), rope.part(bend, rope.size - 1), stop, to);
                if (second != null) return first.then(second);
            }
            return null;
        }

        /** Along a rope, facing as at its end all the time, or null if that comes too close to something. */
        private Path facingOneWay(Net net, Rope rope, Pose from, Pose to) {
            Points points = new Points(rope, ROUNDED[ROUNDED.length - 1]);
            points.headings = new double[points.x.length];
            Arrays.fill(points.headings, to.heading);
            boolean fits = points.fits(new Limits(net, net.room, from, to, points.length()), net.room, MISSES);
            return fits ? points.path(caution) : null;
        }
    }

    /** True if the goal is so close that the robot needs no way: it goes straight there, and nothing is there or in between, however it turns. */
    public boolean isNextTo(Pose from, Pose to) {
        double inches = from.distanceTo(to), turn = Angles.wrap(to.heading - from.heading), room = ROOMS[ROOMS.length - 1];
        if (inches > NEXT_TO || whatIsAt(to) != null) return false;
        return new Points(from, to, turn).fits(new Limits(between(from, to).net(0), room, from, to, inches), room, MISSES);
    }

    /** Something that stands where the robot should go, or null. */
    public String whatIsAt(Pose place) {
        double c = Math.abs(Math.cos(place.heading)), s = Math.abs(Math.sin(place.heading));
        double x = Math.abs(place.x) + (length * c + width * s) / 2, y = Math.abs(place.y) + (length * s + width * c) / 2;
        if (Math.max(x, y) > wall + INSIDE) return "the wall";
        for (Obstacle o : things) if (o.clearance(place, length, width) < -INSIDE) return "the " + o.name;
        return null;
    }

    /** Pulls the rope as close to each corner as the robot can pass it, facing the way it does there. */
    private void pullCloser(Rope rope, Points way, double room) {
        for (int i = 1; i + 1 < rope.size; i++) {
            if (rope.round[i] == 0) continue;
            double least = Double.MAX_VALUE;
            for (int k = 0; k < way.x.length; k++) {
                double c = Math.cos(way.headings[k]), s = Math.sin(way.headings[k]), dx = rope.x[i] - way.x[k], dy = rope.y[i] - way.y[k];
                double ahead = Math.abs(dx * c + dy * s) - length / 2, left = Math.abs(dy * c - dx * s) - width / 2;
                double outside = Math.sqrt(Math.pow(Math.max(0, ahead), 2) + Math.pow(Math.max(0, left), 2));
                least = Math.min(least, outside > 0 ? outside : Math.max(ahead, left));
            }
            double more = (room - (least - rope.thick[i])) * SHARE, side = Math.signum(rope.round[i]);
            rope.round[i] = side * Math.max(1, Math.abs(rope.round[i]) + more);
        }
    }

    /** How much room there should be around the robot at each place on a way: so many inches, but less next to its ends if it has to. */
    private static final class Limits implements Turning.Room {
        private final Net net;
        private final double most, start, goal, length;

        Limits(Net net, double most, Pose from, Pose to, double length) {
            this.net = net;
            this.most = most;
            this.length = length;
            start = net.clearance(from.x, from.y, Math.cos(from.heading), Math.sin(from.heading));
            goal = net.clearance(to.x, to.y, Math.cos(to.heading), Math.sin(to.heading));
        }

        @Override
        public double at(double distance) {
            return Math.min(most, Math.min(start + AWAY * distance, goal + AWAY * (length - distance)));
        }
    }

    /** Points on a way, how many inches each is from the start, and how the robot faces there. */
    private static final class Points {
        final double[] x, y, s;
        double[] headings;

        Points(Rope rope, double rounded) {
            rope.pull();
            int n = Math.max(8, (int) Math.ceil(rope.length / STEP)) + 1;
            x = new double[n];
            y = new double[n];
            s = new double[n];
            rope.points(x, y);
            int reach = (int) Math.round(rounded * (n - 1) / rope.length);
            Rounding.round(x, reach);
            Rounding.round(y, reach);
            for (int i = 1; i < n; i++) {
                double dx = x[i] - x[i - 1], dy = y[i] - y[i - 1];
                s[i] = s[i - 1] + Math.sqrt(dx * dx + dy * dy);
            }
        }

        /** Straight from one place to another, with a steady turn. */
        Points(Pose from, Pose to, double turn) {
            int n = 13;
            x = new double[n];
            y = new double[n];
            s = new double[n];
            headings = new double[n];
            for (int i = 0; i < n; i++) {
                double share = i / (n - 1.0);
                x[i] = from.x + share * (to.x - from.x);
                y[i] = from.y + share * (to.y - from.y);
                s[i] = share * from.distanceTo(to);
                headings[i] = from.heading + share * turn;
            }
        }

        double length() {
            return s[s.length - 1];
        }

        /** How many points there are on so many inches. */
        int steps(double inches) {
            return (int) Math.round(inches * (s.length - 1) / length());
        }

        Path path(Caution caution) {
            double[] fastest = caution == null ? null : new double[x.length];
            for (int i = 0; caution != null && i < x.length; i++) fastest[i] = caution.fastest(Turning.way(x, y, i) - headings[i]);
            return Path.along(x, y, headings, fastest);
        }

        /** Whether the robot has so much room everywhere, or as much as there should be. It may miss that by a little. */
        boolean fits(Limits limits, double room, double misses) {
            for (int i = 0; i < x.length; i++) {
                double needs = Math.min(room, limits.at(s[i])) - misses, c = Math.cos(headings[i]), sine = Math.sin(headings[i]);
                if (limits.net.clearance(x[i], y[i], c, sine) < needs && limits.net.distance(x[i], y[i], c, sine) < needs) return false;
            }
            return true;
        }
    }
}
