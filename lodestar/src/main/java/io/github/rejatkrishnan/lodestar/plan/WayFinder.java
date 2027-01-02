package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.control.DriveModel;
import io.github.rejatkrishnan.lodestar.control.QuickTimes;
import io.github.rejatkrishnan.lodestar.control.Tuning;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Rounding;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.path.PlainWheels;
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

    /**
     * Where a way goes around a corner, it would like to stay so many inches away. That takes a hundredth of a second longer than with the first
     * number above. But the robot may be an inch or two off, or somebody may push it.
     */
    private static final double LIKES = 3;

    /**
     * The last net is for gaps through which the robot only fits if it doesn't turn. It takes them if any other way is so many inches longer. The
     * second number is for a field with other robots on it, because nobody knows exactly where they are.
     */
    private static final int NARROW = ROOMS.length, RUBS = NARROW + 1, NETS = RUBS + 1;
    private static final double DETOUR = 20, LONG_DETOUR = 40;

    /**
     * After that one comes a net for a robot with plain wheels that something has pushed flat against a wall. It has no room to turn there,
     * and it can't slide away. But one of its corners may push it off the wall while it turns, by so many inches.
     */
    static final double PUSHES_OFF = 0.6;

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

    /** While a robot with plain wheels rolls on like this, it turns by at most so many radians per inch. */
    private static final double BENDS = 0.3;

    /** When the robot has to turn by more than this, it may be quicker to turn the other way around. */
    private static final double BIG = Math.toRadians(120);

    /** With this share of its strength it stops turning. */
    private static final double STOPS_TURNING = 0.7;

    /**
     * What {@link Turning} finds is only for choosing between ways. The real thing takes so many times as long, and so many seconds more to get
     * going and to stop. On average, that is 0.06 seconds off. A turn on the spot takes the last number of seconds to end.
     */
    private static final double LONGER = 1.04, BEGINS = 0.36, ENDS = 0.1;

    /** With plain wheels it is there so many seconds sooner than that, because it may stop a little beside its goal. */
    private static final double SOONER = 0.15;

    /** A part that is shorter than so many inches is none, and a turn of less than so many radians on the spot, too. */
    private static final double TINY = 0.05, NO_TURN = 0.1;

    /** Paths are planned with this share of the hardest push that the robot may get. */
    private static final double PLANNED = 0.7;

    /**
     * A robot with plain wheels drives through a bend of less than this. At a sharper one, it may also stop and turn on the spot, and at a
     * bend of more than the second number it always does.
     */
    private static final double SHARP = Math.toRadians(40), TOO_SHARP = Math.toRadians(130);

    /** In a narrow lane, it also tries to go straight to its goal if it only has to turn by so many radians on the spot before and after that. */
    private static final double A_LITTLE = Math.toRadians(45);

    /**
     * When it bends its way by more radians per inch than this, it almost turns on the spot while it rolls, and it can't do that exactly.
     * So each radian per inch more counts like so many seconds, and then it rather stops there. Wheels of rubber at both ends scrape over
     * the floor in a bend, and nobody knows just how much, so that counts sooner with them.
     */
    private static final double TIGHT = 0.1, TOO_TIGHT = 20;
    private static final double SCRAPES_TIGHT = 0.06, SCRAPES_TOO_TIGHT = 30;

    /** With plain wheels, its bends get rounded over so many inches to both sides. */
    private static final double[] ROLLED = {16, 8, 3, 2};

    private final double length, width, wall;
    private final List<Obstacle> things, offLimits;
    private final boolean exact; // whether everything stands just where the list says
    private final Caution caution; // or null
    private final Net[] nets;
    private final QuickTimes[] quick = new QuickTimes[1]; // for plain wheels, as soon as somebody wants to know
    private final boolean plain; // the robot has plain wheels
    private final double pivot; // how many inches in front of its middle it turns around then
    private WayFinder anywhere; // the same if nothing was off limits

    /**
     * @param length how long the robot is, in inches, and {@code width} how wide
     * @param wall inches from the middle of the field to its walls
     * @param things what stands on the field
     * @param offLimits where the robot has no business, such as the other alliance's side. It only goes there if it starts there already, or
     *     if somebody sends it there
     */
    public WayFinder(double length, double width, double wall, List<Obstacle> things, List<Obstacle> offLimits) {
        this(length, width, wall, things, offLimits, true, null, new Net[NETS], false, 0);
    }

    private WayFinder(double length, double width, double wall, List<Obstacle> things, List<Obstacle> offLimits, boolean exact, Caution caution,
            Net[] nets, boolean plain, double pivot) {
        this.length = length;
        this.width = width;
        this.wall = wall;
        this.things = new ArrayList<>(things);
        this.offLimits = new ArrayList<>(offLimits);
        this.exact = exact;
        this.caution = caution;
        this.nets = nets;
        this.plain = plain;
        this.pivot = pivot;
    }

    /**
     * Finds ways for a robot with plain wheels instead of mecanum wheels. It can't slide to the side, so it faces the way it goes, or looks back over
     * its shoulder. It turns on the spot before it sets off and at the end, as far as it has to, and where its way bends sharply.
     *
     * @param pivot how many inches in front of its middle the robot turns around
     */
    public WayFinder onPlainWheels(double pivot) {
        return new WayFinder(length, width, wall, things, offLimits, exact, caution, new Net[NETS], true, pivot);
    }

    /** Works out all the lines between the things on the field ahead of time. That takes a few milliseconds on a Control Hub. */
    public void getReady() {
        net(0);
        net(NARROW);
    }

    /**
     * Finds the ways for a robot that has to go around these things, too. Nobody knows exactly where they are. So it only passes through a
     * narrow gap if any other way is much longer.
     */
    public WayFinder besides(List<Obstacle> others) {
        List<Obstacle> all = new ArrayList<>(things);
        all.addAll(others);
        return new WayFinder(length, width, wall, all, offLimits, false, caution, new Net[NETS], plain, pivot);
    }

    /** Finds ways for a robot that may only go as fast as this says. It turns so that it may go faster if that is worth it. */
    public WayFinder with(Caution its) {
        return new WayFinder(length, width, wall, things, offLimits, exact, its, nets, plain, pivot);
    }

    private Net net(int i) {
        if (nets[i] != null) return nets[i];
        List<Obstacle> all = new ArrayList<>(things);
        all.addAll(offLimits);
        double room = i == NARROW ? ROOMS[1] : ROOMS[Math.min(i, ROOMS.length - 1)];
        return nets[i] = new Net(length, width, i == NARROW, room, i == RUBS ? -PUSHES_OFF : room, wall, all, plain, pivot);
    }

    /** Who finds the way: if the robot is already where it has no business, or somebody sends it there, nothing is off limits. */
    private WayFinder between(Pose from, Pose to) {
        for (Obstacle o : offLimits) {
            if (o.distanceTo(from.x, from.y) > 0 && o.distanceTo(to.x, to.y) > 0) continue;
            if (anywhere == null) {
                anywhere = new WayFinder(length, width, wall, things, Collections.emptyList(), exact, caution, new Net[NETS], plain, pivot);
            }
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
        private final double speed, way, rolls, turns, bends;
        private final double[] atStart, atGoal; // inches to each thing there
        private final Turning turning;
        private final QuickTimes times; // for plain wheels
        private final Rope[] ropes = new Rope[NETS], straight = new Rope[NETS]; // the second ones for plain wheels, without curves
        private final boolean[] looked = new boolean[NETS];
        private final boolean scrapes; // the robot has only wheels of rubber

        Search(Pose from, Twist velocity, Pose to, DriveModel model, Tuning tuning, double volts) {
            double grip = Math.min(tuning.grip * Math.min(model.maxBrakeX, model.maxBrakeY), PLANNED * tuning.hardestPush());
            turns = STOPS_TURNING * model.maxAccelW;
            scrapes = model.scrapes;
            this.to = to;
            if (plain && (quick[0] == null || !quick[0].isFor(model, volts))) quick[0] = new QuickTimes(model, tuning, volts);
            times = quick[0];
            speed = plain ? Math.abs(velocity.vx) : Math.hypot(velocity.vx, velocity.vy);
            way = plain ? (velocity.vx < 0 ? -1 : 1) : from.heading + Math.atan2(velocity.vy, velocity.vx);
            rolls = plain ? times.inchesToStop(speed) : speed * speed / (2 * grip);
            bends = plain && rolls > ROLLS ? Math.max(-BENDS, Math.min(BENDS, velocity.omega / speed)) : 0;
            double turns = plain && rolls > ROLLS ? 0 : velocity.omega * Math.abs(velocity.omega) / (2 * this.turns); // until it has stopped that
            start = turned(from, turns);
            turning = new Turning(model, volts, grip, caution);
            atStart = net(0).surroundings.each(start);
            atGoal = net(0).surroundings.each(to);
        }

        private Surroundings.Limits limits(Net net, double room, Points points) {
            return net.surroundings.new Limits(room, room, AWAY, atStart, atGoal, points.length());
        }

        Path find() {
            Rope wide = null;
            for (int i = 0; i < NARROW && wide == null; i++) wide = rope(i);
            Rope gap = rope(NARROW);
            boolean worthIt = gap != null && (wide == null ? exact : gap.length < wide.length - (exact ? DETOUR : LONG_DETOUR));
            if (plain) {
                Stretch last = quickest(worthIt);
                return last == null ? null : path(last);
            }
            Path found = worthIt ? quick(NARROW, MISSES) : null;
            for (int i = 0; i < NARROW && found == null; i++) {
                found = quick(i, MISSES);
                if (found != null) break;
                turning.looksCloser = true;
                found = quick(i, MISSES);
                turning.looksCloser = false;
            }
            for (int i = 0; i < NARROW && found == null; i++) found = withStop(i);
            return found != null ? found : quick(NARROW, JUST_FITS);
        }

        /** About how many seconds the way takes. */
        double seconds() {
            Rope rope = null;
            for (int i = 0; i < (plain ? NETS : RUBS) && rope == null; i++) rope = rope(i);
            if (rope == null) return Double.POSITIVE_INFINITY;
            double turn = Angles.wrap(to.heading - start.heading);
            if (rope.length < STEP) return ENDS + (plain ? times.turnSeconds(turn) : 2 * Math.sqrt(Math.abs(turn) / turns));
            if (plain) {
                Rope gap = rope(NARROW);
                Stretch last = soonest(gap != null && gap.length < rope.length - (exact ? DETOUR : LONG_DETOUR) ? gap : rope, null, 0);
                last = sooner(last, straight(0), null, 0);
                return last == null ? Double.POSITIVE_INFINITY : last.seconds - last.worse - SOONER;
            }
            Net net = net(0);
            Points points = new Points(rope.copy(), ROUNDED[0]);
            turning.plan(points.x, points.y, points.s, start.heading, turn, speed, limits(net, 0, points));
            return BEGINS + LONGER * turning.seconds;
        }

        /** The shortest way in one of the nets, or null. */
        private Rope rope(int i) {
            if (!looked[i]) ropes[i] = rope(i, plain);
            looked[i] = true;
            return ropes[i];
        }

        private Rope rope(int i, boolean curves) {
            if (rolls <= ROLLS) return net(i).find(start, to, curves);
            return plain ? net(i).roll(start, (int) way, rolls, bends, to, curves) : net(i).find(start, way, rolls, BACK, to);
        }

        // ---- With plain wheels ----------------------------------------------------------------------------------

        /** The last part of the best way, or null if there is none. */
        private Stretch quickest(boolean throughTheGap) {
            Stretch found = throughTheGap ? rolls(NARROW, MISSES) : null, tooFast = null;
            for (int i = 0; i < NARROW && found == null; i++) {
                found = rolls(i, MISSES);
                if (found == null || !isTooFast(found.first())) continue;
                if (tooFast == null) tooFast = found; // closer to something, it may have more room to get slower
                found = null;
            }
            if (found == null) found = tooFast != null ? tooFast : rolls(NARROW, JUST_FITS);
            return found != null ? found : rolls(RUBS, MISSES);
        }

        private boolean isTooFast(Points first) {
            return first.begins < 0 || first.begins > 0 && times.isTooFast(first.s, first.headings, first.begins);
        }

        /** Along a rope, with a stop at some of its sharp bends, or null if the robot would come too close to something. */
        private Stretch rolls(int i, double misses) {
            Rope rope = rope(i);
            Stretch last = rope == null || rope.length < STEP ? null : soonest(rope, net(i), misses);
            if (rope != null && rope.curved) {
                if (straight[i] == null) straight[i] = rope(i, false);
                last = sooner(last, straight[i], net(i), misses);
            }
            return sooner(last, straight(i), net(i), misses);
        }

        /** The quicker one of the two: what it has found already, or the way along this rope. Either may be null. */
        private Stretch sooner(Stretch found, Rope rope, Net net, double misses) {
            Stretch other = rope == null || rope.length < STEP ? null : soonest(rope, net, misses);
            return other != null && (found == null || other.seconds < found.seconds) ? other : found;
        }

        /** Straight to the goal with a small turn on the spot before and after that, if there is room for it. */
        private Rope straight(int i) {
            return rolls > ROLLS ? null : net(i).straight(start, to, A_LITTLE);
        }

        private Path path(Stretch last) {
            List<Stretch> all = new ArrayList<>();
            for (Stretch one = last; one != null; one = one.before) all.add(0, one);
            Points first = last.first();
            double[][] x = new double[all.size()][], y = new double[all.size()][];
            boolean[] backward = new boolean[all.size()];
            for (int k = 0; k < x.length; k++) {
                x[k] = all.get(k).points.x;
                y[k] = all.get(k).points.y;
                backward[k] = all.get(k).points.backward;
            }
            double c = Math.cos(start.heading), s = Math.sin(start.heading);
            return PlainWheels.way(x, y, backward, pivot, new Pose(first.x[0] - pivot * c, first.y[0] - pivot * s, start.heading), to);
        }

        /**
         * Where to stop on a rope, and which parts between two stops to drive ahead and which ones backward. Returns the last part, or null
         * if there is no way.
         *
         * @param net says where there is room, or null if it only has to be a guess
         */
        private Stretch soonest(Rope rope, Net net, double misses) {
            List<Integer> stops = new ArrayList<>();
            stops.add(0);
            for (int i = 1; i + 1 < rope.size; i++) {
                if (rope.round[i] == 0 && rope.bends(i) > SHARP || i == rope.first || i == rope.last || i == rope.rolledOut) stops.add(i);
            }
            stops.add(rope.size - 1);
            List<List<Stretch>> ends = new ArrayList<>(); // the quickest ones that end at each stop
            for (int to = 1; to < stops.size(); to++) {
                List<Stretch> here = new ArrayList<>();
                ends.add(here);
                double before = rope.length;
                for (int from = to - 1; from >= 0; from--) {
                    if (from + 1 < to && rope.bends(stops.get(from + 1)) > TOO_SHARP) break;
                    Rope part = rope.part(stops.get(from), stops.get(to));
                    part.pull();
                    if (part.length < TINY) continue;
                    for (int way = 0; way < 2; way++) {
                        Points points = net == null ? new Points(part, ROLLED[1], way == 1, pivot)
                                : stretch(net, part, way == 1, rope, stops.get(from), misses);
                        Stretch best = points == null ? null : after(from == 0 ? null : ends.get(from - 1), points, net);
                        if (best != null) here.add(best);
                    }
                }
            }
            Stretch best = null;
            for (Stretch last : ends.get(ends.size() - 1)) {
                double turn = Angles.wrap(last.faces() - to.heading);
                if (net != null && Math.abs(turn) > NO_TURN && !net.canTurn(to, turn)) continue;
                last.seconds += times.turnSeconds(turn) + ENDS;
                if (best == null || last.seconds < best.seconds) best = last;
            }
            return best;
        }

        /** The quickest way to drive such a part after one of these, or at the start if there are none, or null. */
        private Stretch after(List<Stretch> all, Points points, Net net) {
            double turn = Angles.wrap(points.headings[0] - start.heading);
            if (all == null) {
                if (net != null && Math.abs(turn) > NO_TURN && !net.canTurn(start, turn)) return null;
                return new Stretch(null, points, times.turnSeconds(turn) + seconds(points));
            }
            Stretch best = null;
            for (Stretch before : all) {
                double faces = before.faces(), its = Angles.wrap(points.headings[0] - faces);
                double seconds = before.seconds + times.turnSeconds(its) + seconds(points);
                if (best != null && seconds >= best.seconds) continue;
                Pose stop = new Pose(points.x[0] - pivot * Math.cos(faces), points.y[0] - pivot * Math.sin(faces), faces);
                if (net == null || Math.abs(its) < NO_TURN || net.canTurn(stop, its)) best = new Stretch(before, points, seconds);
            }
            return best;
        }

        /** The quickest line along one part of the way, ahead or backward, or null if there is no room for any. */
        private Points stretch(Net net, Rope tight, boolean backward, Rope all, int first, double misses) {
            double before = 0;
            if (first > 0) {
                Rope until = all.part(0, first);
                until.pull();
                before = until.length;
            }
            Surroundings.Limits limits = net.surroundings.new Limits(net.room, net.atWall, Net.ROLLS_AWAY, atStart, atGoal, all.length, false);
            Points best = null;
            for (int k = 0; k < ROLLED.length && best == null; k++) {
                boolean stays = k + 1 == ROLLED.length;
                Rope rope = tight.copy();
                for (int round = stays ? TIMES : 1; round <= TIMES; round++) {
                    Points points = new Points(rope, ROLLED[k], backward, pivot);
                    points.begins = !all.moves || first > 0 ? 0 : backward == way < 0 ? speed : -speed;
                    double least = best == null ? Double.POSITIVE_INFINITY : seconds(best);
                    if (seconds(points) < least && points.fits(limits, before, misses)) best = points;
                    if (round < TIMES) pullCloser(rope, points, LIKES);
                }
            }
            return best;
        }

        /** About how long such a part takes, from one stop to the next, or much longer if the robot is too fast for it. */
        private double seconds(Points points) {
            if (points.seconds > 0) return points.seconds;
            double most = caution == null ? Double.POSITIVE_INFINITY : caution.fastest(points.backward ? Math.PI : 0);
            double back = Math.max(0, -points.begins); // it can't just turn back while it rolls. It only tries that if there is no other way
            points.worse = QuickTimes.PENALTY * back
                    + (scrapes ? SCRAPES_TOO_TIGHT : TOO_TIGHT) * Math.max(0, points.tightest() - (scrapes ? SCRAPES_TIGHT : TIGHT));
            return points.seconds = points.worse + times.seconds(points.s, points.headings, Math.max(0, points.begins), most);
        }

        // ---- With mecanum wheels --------------------------------------------------------------------------------

        /** A way without a stop, or null if the robot would come too close to something. */
        private Path quick(int i, double misses) {
            Rope tight = rope(i);
            if (tight == null || tight.length < STEP) return null;
            Net net = net(i);
            double turn = Angles.wrap(to.heading - start.heading), soonest = Double.MAX_VALUE;
            Points best = null;
            for (int k = 0; k < ROUNDED.length && best == null; k++) {
                boolean stays = k + 1 == ROUNDED.length;
                double wish = stays ? net.room : LIKES; // also where it is narrow, it leaves as much room as it can
                for (int way = Math.abs(turn) > BIG ? 1 : 0; way >= 0; way--) {
                    double turns = turn - way * Math.signum(turn) * 2 * Math.PI;
                    Rope rope = tight.copy();
                    for (int round = stays ? TIMES : 1; round <= TIMES; round++) {
                        Points points = new Points(rope, ROUNDED[k]);
                        points.headings = turning.plan(points.x, points.y, points.s, start.heading, turns, speed, limits(net, wish, points));
                        Rounding.round(points.headings, points.steps(TURNS_ROUNDED));
                        if (turning.seconds < soonest && points.fits(limits(net, net.room, points), misses)) {
                            best = points;
                            soonest = turning.seconds;
                        }
                        if (round < TIMES) pullCloser(rope, points, wish);
                    }
                }
            }
            return best == null ? null : best.path();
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
            Surroundings its = net.surroundings;
            Surroundings.Limits limits = its.new Limits(net.room, net.room, AWAY, its.each(from), its.each(to), points.length());
            return points.fits(limits, MISSES) ? points.path() : null;
        }
    }

    /** A part of the way of a robot with plain wheels, between two stops, and the quickest way until there. */
    private static final class Stretch {
        final Stretch before; // or null
        final Points points;
        final double worse; // so many of these seconds only count against it, because of its tight bends. It doesn't take them
        double seconds; // from the start to its end

        Stretch(Stretch before, Points points, double seconds) {
            this.before = before;
            this.points = points;
            this.seconds = seconds;
            worse = points.worse + (before == null ? 0 : before.worse);
        }

        double faces() {
            return points.headings[points.headings.length - 1];
        }

        /** Where the whole way begins. */
        Points first() {
            return before == null ? points : before.first();
        }
    }

    /** True if the goal is so close that the robot needs no way: it goes straight there, and nothing is there or in between, however it turns. */
    public boolean isNextTo(Pose from, Pose to) {
        double inches = from.distanceTo(to), turn = Angles.wrap(to.heading - from.heading), room = ROOMS[ROOMS.length - 1];
        if (!plain && inches > NEXT_TO || whatIsAt(to) != null) return false;
        if (plain) return between(from, to).rollsStraight(from, to);
        Surroundings its = between(from, to).net(0).surroundings;
        return new Points(from, to, turn).fits(its.new Limits(room, room, AWAY, its.each(from), its.each(to), inches), MISSES);
    }

    /** Whether the robot has plain wheels, and how many inches in front of its middle it turns around then. */
    boolean isPlain() {
        return plain;
    }

    double pivot() {
        return pivot;
    }

    /** Where the robot is once it has turned so far on the spot, in radians. The middle of one with plain wheels may swing to the side then. */
    Pose turned(Pose from, double turn) {
        double heading = from.heading + turn;
        if (!plain) return new Pose(from.x, from.y, heading);
        return new Pose(from.x + pivot * (Math.cos(from.heading) - Math.cos(heading)),
                from.y + pivot * (Math.sin(from.heading) - Math.sin(heading)), heading);
    }

    /**
     * Whether a robot with plain wheels has room to turn so far on the spot there, in radians.
     *
     * @param roomy whether it needs an inch around its corners, because it never knows exactly where it is. Otherwise it only has to fit.
     */
    boolean canTurn(Pose there, double turn, boolean roomy) {
        return Math.abs(turn) < NO_TURN || net(ROOMS.length - (roomy ? 2 : 1)).canTurn(there, turn);
    }

    /** Whether a robot with plain wheels has room to turn toward that place or away from it, to go straight there, and to turn again. */
    private boolean rollsStraight(Pose from, Pose to) {
        Net net = net(ROOMS.length - 1);
        double inches = Math.hypot(net.ropeX(to) - net.ropeX(from), net.ropeY(to) - net.ropeY(from));
        if (inches > NEXT_TO) return false;
        return inches < STEP ? net.canTurn(from, Angles.wrap(to.heading - from.heading)) : straight(from, to, false) != 0;
    }

    /**
     * The same for a place that is at least an inch away. Returns 1 if it goes there ahead, -1 if it goes backward because it has to turn less then,
     * or 0 if there is no room for that.
     */
    int straight(Pose from, Pose to, boolean roomy) {
        Net net = net(ROOMS.length - (roomy ? 2 : 1));
        double dx = net.ropeX(to) - net.ropeX(from), dy = net.ropeY(to) - net.ropeY(from), inches = Math.hypot(dx, dy), way = Math.atan2(dy, dx);
        double ahead = Math.abs(Angles.wrap(way - from.heading)) + Math.abs(Angles.wrap(to.heading - way));
        boolean backward = ahead > Math.PI + 1e-6; // both turns together are half a turn less then
        double faces = backward ? way + Math.PI : way, turn = Angles.wrap(faces - from.heading), back = Angles.wrap(faces - to.heading);
        if (Math.abs(turn) > NO_TURN && !net.canTurn(from, turn) || Math.abs(back) > NO_TURN && !net.canTurn(to, back)) return 0;
        Rope rope = new Rope();
        rope.add(net.ropeX(from), net.ropeY(from), 0, 0);
        rope.add(net.ropeX(to), net.ropeY(to), 0, 0);
        Surroundings its = net.surroundings;
        Surroundings.Limits limits = its.new Limits(net.room, net.room, Net.ROLLS_AWAY, its.each(from), its.each(to), inches, false);
        return new Points(rope, 0, backward, pivot).fits(limits, 0, MISSES) ? backward ? -1 : 1 : 0;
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
                double c = Math.cos(way.headings[k]), s = Math.sin(way.headings[k]), dx = rope.x[i] - way.middleX[k], dy = rope.y[i] - way.middleY[k];
                double ahead = Math.abs(dx * c + dy * s) - length / 2, left = Math.abs(dy * c - dx * s) - width / 2;
                double outside = Math.sqrt(Math.pow(Math.max(0, ahead), 2) + Math.pow(Math.max(0, left), 2));
                least = Math.min(least, outside > 0 ? outside : Math.max(ahead, left));
            }
            double more = (room - (least - rope.thick[i])) * SHARE, side = Math.signum(rope.round[i]);
            rope.round[i] = side * Math.max(1, Math.abs(rope.round[i]) + more);
        }
    }

    /** Points on a way, how many inches each is from the start, and how the robot faces there. */
    private static final class Points {
        final double[] x, y, s, middleX, middleY; // the last two are where the middle of the robot is meanwhile
        double[] headings;
        boolean backward; // with plain wheels
        double begins, seconds; // how fast the robot is at the start, below 0 if the other way, and how long it takes, once somebody has asked
        double worse; // the part of these seconds that only counts against it

        Points(Rope rope, double rounded) {
            this(rope, rounded, 0);
        }

        /**
         * The same for a robot with plain wheels, which faces the way it goes, or looks back. It turns around a point so far in front of
         * its middle.
         */
        Points(Rope rope, double rounded, boolean backward, double pivot) {
            this(rope, rounded, pivot);
            this.backward = backward;
            headings = PlainWheels.headings(x, y, backward);
            for (int i = 0; pivot != 0 && i < x.length; i++) {
                middleX[i] = x[i] - pivot * Math.cos(headings[i]);
                middleY[i] = y[i] - pivot * Math.sin(headings[i]);
            }
        }

        private Points(Rope rope, double rounded, double pivot) {
            rope.pull();
            int n = Math.max(8, (int) Math.ceil(rope.length / STEP)) + 1;
            x = new double[n];
            y = new double[n];
            s = new double[n];
            middleX = pivot == 0 ? x : new double[n];
            middleY = pivot == 0 ? y : new double[n];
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
            x = middleX = new double[n];
            y = middleY = new double[n];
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

        /** The most radians per inch by which its way bends. */
        double tightest() {
            double most = 0;
            for (int i = 1; i < s.length; i++) most = Math.max(most, Math.abs(headings[i] - headings[i - 1]) / Math.max(1e-6, s[i] - s[i - 1]));
            return most;
        }

        /** How many points there are on so many inches. */
        int steps(double inches) {
            return (int) Math.round(inches * (s.length - 1) / length());
        }

        Path path() {
            return Path.along(x, y, headings);
        }

        /** Whether the robot has enough room everywhere. It may miss that by so many inches. */
        boolean fits(Surroundings.Limits limits, double misses) {
            return fits(limits, 0, misses);
        }

        /** The same if these points come so many inches after the beginning of the whole way. */
        boolean fits(Surroundings.Limits limits, double before, double misses) {
            for (int i = 0; i < x.length; i++) {
                if (!limits.fits(before + s[i], middleX[i], middleY[i], Math.cos(headings[i]), Math.sin(headings[i]), misses)) return false;
            }
            return true;
        }
    }
}
