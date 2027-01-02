package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.control.DriveModel;
import io.github.rejatkrishnan.lodestar.control.PathFollower;
import io.github.rejatkrishnan.lodestar.control.Tuning;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.path.PathSample;
import io.github.rejatkrishnan.lodestar.plan.Strokes.Balls;
import io.github.rejatkrishnan.lodestar.plan.Strokes.Stroke;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.function.Supplier;

/**
 * Finds a quick way over balls that lie on the floor, so that they get into the robot's intake.
 *
 * <p>It begins with all the directions from which the robot can drive straight over each ball, see {@link Strokes}. Then it strings these strokes
 * together: again and again it goes on from the few quickest ways so far, until the robot has as many balls as it may take. In the end it puts the
 * best few together for real, around whatever stands on the field, and works out how long they take.
 */
public final class WayToBalls {
    /** It thinks about so many balls, the nearest ones. */
    private static final int NEAREST = 12;

    /** It goes on from so many of the quickest ways to each number of balls, but only from so many to the same ones. */
    private static final int KEEPS = 8, SAME = 2;

    /** It puts so many ways together for real. If the robot can't drive some of them, it tries others, up to the second number. */
    private static final int EXACTLY = 3, TRIES = 8;

    /** A robot that is faster than so many in/s first goes on a little the way it does, if the ball lies further off that than the second number. */
    private static final double ROLLS = 10, OFF_ITS_WAY = Math.toRadians(25);

    /** Where its way turns off by more than this, the robot stops. */
    private static final double BACK = Math.toRadians(115);

    /** It turns while it drives, but by no more than so many radians for each inch. Where that isn't enough, it stops and turns on the spot. */
    private static final double TWIST = 0.3;

    /** Between two balls that are further apart than this, in inches, {@link WayFinder} knows better how to turn on the way. */
    private static final double LONG = 24;

    /** On its way between two balls, the robot stays so many inches away from everything. Next to where it is already closer, that may be less. */
    private static final double ROOM = 1.2, AWAY = 0.3;

    /** Once the corners are rounded, it looks every so many inches whether at least so many inches are left. At a wall that may be less. */
    private static final double CHECKS = 1, CLOSEST = 1, AT_WALL = Strokes.AT_WALL - 0.1, TINY = 1e-6;

    /** A ball gets into the intake from in front, or from its side if it is not further than so many inches behind the front. */
    private static final double BEHIND = 1;

    /**
     * Once it is on its way, a ball may turn out to be so many inches inside of the end of the intake, and so many nearer or further away. If it was
     * planned worse than that, it may turn out to be so many inches worse again.
     */
    private static final double LEAST = 0.5, MOVED = 3, WORSE = 0.3;

    /** It costs so many seconds if the robot may get one more ball right after the last one that it may have. */
    private static final double ONE_MORE = 2;

    /**
     * If the end of the intake hits a ball, up to so many inches further out, nobody knows whether that gets in. The same if the intake touches one,
     * nearly touches it, up to so many inches away, and the robot turns off before it has that. So each of them costs so many seconds, and one that
     * the robot pushes away with its frame this share of them.
     */
    private static final double BY_THE_WAY = 1, ALMOST = 0.3, MAYBE = 0.5, PUSHED = 0.5;

    /** On its way, it looks every so many inches whether it would get a ball that it must not take. */
    private static final double LOOKS = 2;

    /** So many inches behind a ball, it turns off to the next one. */
    private static final double BEHIND_IT = 1;

    /**
     * If the robot pushed away one of the balls that it wants with its frame, or barely got one, it goes straight on from so many inches further
     * behind that. A ball for which that doesn't help costs so many seconds. It touches one if that is closer than so many inches, but not one that
     * is right in front of the intake, or up to so many inches inside. While it turns on the spot, it looks every so many radians.
     */
    private static final double EARLIER = 5, FLAW = 1, TOUCHES = 0.5, INSIDE = 4, TURNS_BY = 0.15;

    /** If it turns by more on its way to a ball than half of the angle with this cosine, nobody knows which others get in there: by 60 degrees. */
    private static final double LITTLE = 0.866;

    /** It is on its way over a ball already if it is no more than so many inches beside that, and faces so nearly there. */
    private static final double BESIDE = 0.75, NEARLY = Math.toRadians(6);

    /** Paths are planned with this share of the hardest push that the robot may get. With this share of its strength it turns. */
    private static final double PLANNED = 0.7, TURNS = 0.7;

    /** Driving and turning at once takes as long as the slower one of them, and this share of the other one. */
    private static final double BOTH = 0.25;

    /**
     * The way that the robot goes afterwards takes about so many times as long as a straight line at full speed: it leads around things, and the
     * robot looks out for others there.
     */
    private static final double LONGER = 1.3;

    /** Over a ball that lies alone, the robot goes no faster than so many in/s. */
    public static final double OVER_ONE = Strokes.FAST;

    /** A ball that has just got in was no more than so many inches in front of the intake. So many inches past it, it surely counts. */
    private static final double JUST_IN = 1, COUNTS = 0.5;

    /** A stop on the way takes so many seconds. So does it, about, to go around something. */
    private static final double STOP = 0.2, AROUND = 0.6;

    /**
     * With plain wheels, it goes straight on over a ball if the point that it turns around is no more than so many inches beside that line. To roll
     * through a bend takes so many seconds for each radian.
     */
    private static final double IN_LINE = 0.3, BENDS = 0.3;

    /** A way over some balls. */
    public static final class Found {
        /** It ends where the robot has to stop, or behind the last ball. */
        public final Path path;

        /** The balls on this path, and how many inches along it each of them is in the robot. */
        public final List<SeenBall> balls;
        public final List<Double> at;

        /** At its end, the robot has to wait so many seconds until the balls there are in. That is at a wall. 0 if they get in on the way. */
        public final double waits;

        /**
         * About how many seconds it takes until all balls are in, also those that come after this path, and the robot is where it goes afterwards. If
         * it may push a ball away before it gets that, this counts as a second more.
         */
        public final double seconds;

        /** So many seconds more than if the robot went there right away, without any of these balls. */
        public final double more;

        /** How many balls these are. */
        public final int many;

        private final double[][] times; // when the robot is at each stored point of each leg, if it begins from a standstill
        private final double[][] planned; // how far ahead of the intake each ball is once it should be in, and how far to the left
        final int flaws; // so many of its balls it may push away, or barely gets

        private Found(Path path, List<SeenBall> balls, List<Double> at, double[][] planned, double[][] times, double waits, double seconds,
                double more, int many, int flaws) {
            this.path = path;
            this.balls = balls;
            this.at = at;
            this.planned = planned;
            this.times = times;
            this.waits = waits;
            this.seconds = seconds;
            this.more = more;
            this.many = many;
            this.flaws = flaws;
        }

        /** The same way, but first the robot goes on along the one that it is on now. That takes it so many seconds. */
        public Found after(Lead lead, double takes) {
            Path whole = lead.then(path), first = whole.legs().get(0), was = path.legs().get(0);
            double longer = first.length() - was.length();
            List<Double> later = new ArrayList<>();
            for (double each : at) later.add(each + longer);
            double[][] all = new double[times.length][];
            for (int k = 1; k < all.length; k++) {
                all[k] = times[k].clone();
                for (int i = 0; i < all[k].length; i++) all[k][i] += takes;
            }
            all[0] = new double[first.size()];
            for (int i = 0; i < all[0].length; i++) {
                double on = i * first.step() - longer;
                int its = Math.max(0, Math.min(times[0].length - 1, (int) Math.round(on / was.step())));
                all[0][i] = on < 0 ? takes * (1 + on / longer) : takes + times[0][its];
            }
            return new Found(whole, balls, later, planned, all, waits, seconds + takes, more, many, flaws);
        }

        /** About how many of these seconds are left once the robot is so many inches along the path. */
        public double secondsLeft(double inches) {
            return seconds - when(path, times, inches);
        }

        /**
         * So many inches along the path, the robot has to wait for a ball that still rolls there, or {@code Double.MAX_VALUE} if they all
         * come in time.
         *
         * @param from the robot is already so many inches along it
         * @param front it stops so many inches before it would have the ball
         */
        public double waitsFor(double from, double now, double front) {
            double waits = Double.MAX_VALUE;
            for (int i = 0; i < balls.size(); i++) {
                double inches = at.get(i);
                if (inches < from || inches - front > waits) continue;
                if (balls.get(i).comesIn(now) > secondsLeft(from) - secondsLeft(inches)) waits = Math.max(from, inches - front);
            }
            return waits;
        }

        /** How many balls are left then. Some may be in the robot already, although it should only get them further on. */
        public int ballsLeft(double inches, List<SeenBall> inside) {
            int left = many;
            for (int i = 0; i < balls.size(); i++) if (at.get(i) < inches || inside.contains(balls.get(i))) left--;
            return left;
        }

        /** How many inches along the path the next ball gets in, or infinite if there is none any more. */
        public double next(double inches, List<SeenBall> inside) {
            double next = Double.POSITIVE_INFINITY;
            for (int i = 0; i < balls.size(); i++) if (at.get(i) >= inches && !inside.contains(balls.get(i))) next = Math.min(next, at.get(i));
            return next;
        }
    }

    private final Intake intake;
    private final double wall;
    private final List<Obstacle> things;
    private final Surroundings surroundings; // seen from its intake
    private final WayFinder finder;
    private final Caution caution;
    private final DriveModel model;
    private final Tuning tuning;
    private final double volts, fastest, push, turnsFastest, turnPush;
    private final boolean plain, backward; // it has plain wheels, and if its intake looks back, it goes backward over the balls
    private final double pivot; // how many inches in front of its middle it turns around then

    /**
     * @param wall inches from the middle of the field to its walls
     * @param things whatever the robot has to stay away from, also other robots
     * @param finder finds ways around all these
     * @param caution how fast the robot may go in each direction, because its camera doesn't look everywhere
     */
    public WayToBalls(
            Intake intake, double wall, List<Obstacle> things, WayFinder finder, Caution caution, DriveModel model, Tuning tuning, double volts) {
        this.intake = intake;
        this.wall = wall;
        this.things = things;
        surroundings = new Surroundings(intake.reach, intake.side, wall, things);
        this.finder = finder;
        this.caution = caution;
        this.model = model;
        this.tuning = tuning;
        this.volts = volts;
        plain = finder.isPlain();
        pivot = finder.pivot();
        backward = Math.cos(intake.faces) < 0;
        fastest = plain ? model.topSpeedForward(volts) : Math.min(model.topSpeedForward(volts), model.topSpeedStrafe(volts));
        push = Math.min(tuning.grip * (plain ? model.maxBrakeX : Math.min(model.maxBrakeX, model.maxBrakeY)), PLANNED * tuning.hardestPush());
        turnsFastest = model.topSpeedTurn(volts);
        turnPush = TURNS * model.maxAccelW;
    }

    /**
     * Finds a quick way over some of these balls. That takes a while, so it only takes in here where everything is now. Whoever asks what this
     * returns finds the way, also on another thread, or gets null if there is none.
     *
     * @param velocity how the robot already moves, as it sees that itself: ahead, to the left and turning
     * @param wanted the balls that it may take
     * @param unwanted those that must not get into it
     * @param most how many it may take
     * @param worth another ball is worth so many seconds. One that takes longer stays where it is, unless it is the only one
     * @param then where the robot goes afterwards: to the one of these places that it reaches soonest. Where a heading is not a number, it doesn't
     *     matter. Empty if nobody knows that
     */
    public Supplier<Found> over(
            Pose from, Twist velocity, List<SeenBall> wanted, List<SeenBall> unwanted, int most, double worth, List<Pose> then) {
        if (most < 1 || wanted.isEmpty()) return () -> null;
        return new Search(from, velocity, wanted, unwanted, most, worth, then)::find;
    }

    /**
     * A way to a place from where the robot can look for balls, or null if there is none. Balls that must not get into it stay beside it.
     *
     * @param velocity how the robot already moves, as it sees that itself: ahead, to the left and turning
     */
    public Found to(Pose there, Pose from, Twist velocity, List<Obstacle> unwanted) {
        Path path = (unwanted.isEmpty() ? finder : finder.besides(unwanted)).find(from, velocity, there, model, tuning, volts);
        if (path == null) return null;
        double[][] times = PathFollower.forecast(path, model, tuning, volts);
        double seconds = times[times.length - 1][times[times.length - 1].length - 1];
        return new Found(path, Collections.emptyList(), Collections.emptyList(), new double[0][], times, 0, seconds, seconds, 0, 0);
    }

    /** Balls that the robot must not take, as things to go around. */
    public static List<Obstacle> around(List<SeenBall> unwanted) {
        List<Obstacle> all = new ArrayList<>();
        for (SeenBall b : unwanted) all.add(Obstacle.circle("ball", b.stopsAtX(), b.stopsAtY(), b.kind.thick / 2));
        return all;
    }

    /**
     * Whether a way is still good from so many inches along its path on: all of its balls are where they were, and nothing is there that the robot
     * must not take.
     */
    public boolean isStillGood(Found way, double from, List<SeenBall> wanted, List<SeenBall> unwanted) {
        PathSample at = new PathSample();
        for (int i = 0; i < way.balls.size(); i++) {
            if (way.at.get(i) < from) continue;
            if (!wanted.contains(way.balls.get(i))) return false;
            SeenBall b = way.balls.get(i);
            double[] now = atIntake(way.path, way.at.get(i), b.stopsAtX(), b.stopsAtY()), planned = way.planned[i];
            if (Math.abs(now[0]) > Math.max(MOVED, Math.abs(planned[0]) + WORSE)) return false;
            // Where the robot stops at a wall, the ball has to touch the intake in the end. It can't be further away.
            double touches = intake.touches(b.kind.thick / 2);
            if (way.waits > 0 && now[0] > Math.max(touches + way.path.length() - way.at.get(i), planned[0] + WORSE)) return false;
            if (Math.abs(now[1]) > Math.max(intake.half - LEAST, Math.abs(planned[1]) + WORSE)) return false;
        }
        for (double s = Math.max(0, from); s < way.path.length(); s += LOOKS) {
            way.path.sample(s, at);
            double c = Math.cos(at.heading + intake.faces), sine = Math.sin(at.heading + intake.faces);
            for (SeenBall b : unwanted) {
                if (toIntake(at.x, at.y, c, sine, b.stopsAtX(), b.stopsAtY()) < intake.touches(b.kind.thick / 2)) return false;
            }
        }
        return true;
    }

    /**
     * So many inches along a way, the robot has as many balls as it may take, and has to stop, because it would get another one if it went on. It
     * looks no more than so many inches further. {@code Double.MAX_VALUE} if that doesn't happen there.
     *
     * @param balls all that it may take. Some of them may have turned up after the way was found
     */
    public double endsBefore(Found way, double from, double further, List<SeenBall> balls, int most) {
        if (balls.size() <= most) return Double.MAX_VALUE;
        PathSample at = new PathSample();
        List<SeenBall> left = new ArrayList<>(balls);
        double stops = from; // there it has them all, and no other one is near yet
        for (double s = from; s < Math.min(way.path.length(), from + further) + CHECKS; s += CHECKS) {
            way.path.sample(Math.min(s, way.path.length()), at);
            double c = Math.cos(at.heading + intake.faces), sine = Math.sin(at.heading + intake.faces);
            boolean another = false;
            for (int i = left.size() - 1; i >= 0; i--) {
                SeenBall b = left.get(i);
                double dx = b.stopsAtX() - at.x, dy = b.stopsAtY() - at.y, past = intake.line - dx * c - dy * sine;
                if (past > enough() && past < INSIDE && Math.abs(dy * c - dx * sine) < intake.half) {
                    left.remove(i); // it is in
                    stops = Math.max(stops, s - (past - enough()));
                } else {
                    another |= toIntake(at.x, at.y, c, sine, b.stopsAtX(), b.stopsAtY()) < intake.touches(b.kind.thick / 2) + Strokes.OFF;
                }
            }
            if (balls.size() - left.size() < most) continue;
            if (another) return stops;
            stops = s;
        }
        return Double.MAX_VALUE;
    }

    /** So many inches past a ball, the robot may stop. An intake that reaches further than the robot has it sooner. */
    private double enough() {
        return Math.max(COUNTS, Strokes.PAST - intake.early);
    }

    /**
     * The robot is so many inches along a way, and some of its balls seem to have just got in. How many inches along it will the robot be once it is
     * far enough past them? So many as now if it is.
     */
    public double past(Found way, double from, List<SeenBall> inside) {
        double past = from;
        for (SeenBall b : way.balls) {
            if (!inside.contains(b)) continue;
            double ahead = atIntake(way.path, from, b.x, b.y)[0];
            if (ahead < JUST_IN) past = Math.max(past, from + ahead + enough());
        }
        return Math.min(past, Math.max(from, way.path.length()));
    }

    /** Whether one of these balls lies right on a way, no more than so many inches further on. */
    public boolean passesOver(Found way, double from, double ahead, List<SeenBall> balls) {
        PathSample at = new PathSample();
        for (double s = Math.max(0, from); s < Math.min(way.path.length(), from + ahead) && !balls.isEmpty(); s += LOOKS) {
            way.path.sample(s, at);
            double c = Math.cos(at.heading + intake.faces), sine = Math.sin(at.heading + intake.faces);
            for (SeenBall b : balls) if (toIntake(at.x, at.y, c, sine, b.stopsAtX(), b.stopsAtY()) == 0) return true;
        }
        return false;
    }

    /**
     * How many inches a place is ahead of where a ball counts as in, and to the left of the middle of the intake, when the robot is so many inches
     * along a path.
     */
    private double[] atIntake(Path path, double inches, double x, double y) {
        PathSample at = new PathSample();
        path.sample(inches, at);
        double c = Math.cos(at.heading + intake.faces), s = Math.sin(at.heading + intake.faces), dx = x - at.x, dy = y - at.y;
        return new double[] {dx * c + dy * s - intake.line, dy * c - dx * s};
    }

    /**
     * How many inches a place is away from the intake of a robot that is at (x, y), or a large number if it is behind that. The intake looks this
     * way, as a cosine and a sine.
     */
    private double toIntake(double x, double y, double c, double s, double atX, double atY) {
        double dx = atX - x, dy = atY - y, ahead = dx * c + dy * s - intake.reach;
        double beside = Math.max(0, Math.abs(dy * c - dx * s) - intake.half);
        return ahead < -BEHIND ? Double.MAX_VALUE : Math.sqrt(Math.max(0, ahead) * Math.max(0, ahead) + beside * beside);
    }

    /** Strokes one after another. */
    private static final class Way implements Comparable<Way> {
        final Way before; // or null
        final Stroke last;
        final int taken, many;
        final double seconds;
        final boolean stops; // at its end, because the robot would get one ball too many if it rolled on
        double all; // seconds until the robot is where it goes afterwards

        Way(Way before, Stroke last, int taken, int many, double seconds, boolean stops) {
            this.before = before;
            this.last = last;
            this.taken = taken;
            this.many = many;
            this.seconds = all = seconds;
            this.stops = stops;
        }

        List<Way> steps() {
            List<Way> steps = before == null ? new ArrayList<>() : before.steps();
            if (last != null) steps.add(this);
            return steps;
        }

        @Override
        public int compareTo(Way other) {
            return Double.compare(all, other.all);
        }
    }

    private final class Search {
        private final double x, y, heading, looksX, looksY, speed, goesX, goesY; // the heading is where the intake looks
        private final double standsX, standsY; // there it can turn: where it is, or with plain wheels where it will have stopped
        private final Pose from;
        private final Twist velocity;
        private final List<SeenBall> near;
        private final Balls balls, others;
        private final Strokes strokes;
        private final int most;
        private final double worth;
        private final List<Pose> then;
        private final List<Obstacle> unwanted;
        private WayFinder around; // the same, but it also goes around the balls that the robot must not take

        Search(Pose from, Twist velocity, List<SeenBall> wanted, List<SeenBall> unwanted, int most, double worth, List<Pose> then) {
            this.from = from;
            this.velocity = velocity;
            this.most = most;
            this.worth = worth;
            this.then = then;
            Pose stops = finder.turned(from, velocity.omega * Math.abs(velocity.omega) / (2 * turnPush)); // turning
            x = stops.x;
            y = stops.y;
            heading = stops.heading + intake.faces;
            looksX = Math.cos(heading);
            looksY = Math.sin(heading);
            Twist onField = (plain ? new Twist(velocity.vx, 0, 0) : velocity).rotate(from.heading);
            speed = onField.speed();
            goesX = speed < 1e-6 ? 0 : onField.vx / speed;
            goesY = speed < 1e-6 ? 0 : onField.vy / speed;
            double rolls = plain && speed > ROLLS ? speed * speed / (2 * push) : 0;
            standsX = x + rolls * goesX;
            standsY = y + rolls * goesY;
            List<SeenBall> all = new ArrayList<>(wanted);
            all.sort((a, b) -> Double.compare(from(a), from(b)));
            near = all.subList(0, Math.min(NEAREST, all.size()));
            balls = new Balls(near);
            others = new Balls(unwanted);
            this.unwanted = around(unwanted);
            strokes = new Strokes(intake, wall, things, balls, others, most);
        }

        /** How far away a ball will lie. */
        private double from(SeenBall b) {
            return Math.hypot(b.stopsAtX() - x, b.stopsAtY() - y);
        }

        Found find() {
            List<List<Way>> ways = new ArrayList<>(); // to no ball, to one, to two and so on
            for (int i = 0; i <= most; i++) ways.add(new ArrayList<>());
            ways.get(0).add(new Way(null, null, 0, 0, 0, false));
            List<Stroke> all = strokes.all();
            for (int n = 0; n < most; n++) {
                for (Way way : best(ways.get(n))) {
                    goesOn(way, all, ways);
                    Stroke last = way.last;
                    // With plain wheels, it goes straight on from where it turns on the spot.
                    double on = plain ? pivot * Math.cos(intake.faces) : 0, c = last == null ? looksX : last.c, s = last == null ? looksY : last.s;
                    double fromX = (last == null ? standsX : last.toX) + on * c, fromY = (last == null ? standsY : last.toY) + on * s;
                    goesOn(way, strokes.from(fromX, fromY, way.taken), ways);
                    goesOn(way, last == null ? strokes.ahead(x, y, looksX, looksY) : strokes.ahead(last.toX, last.toY, last.c, last.s), ways);
                }
            }
            int enough = 0; // so many balls are worth the time
            double least = Double.POSITIVE_INFINITY;
            for (int n = 1; n <= most; n++) {
                for (Way way : ways.get(n)) {
                    way.all += afterwards(way.last);
                    if (way.all - n * worth >= least) continue;
                    least = way.all - n * worth;
                    enough = n;
                }
            }
            Found found = null;
            for (int n = enough; n > 0 && found == null; n--) found = exactly(ways.get(n));
            return found;
        }

        /** The one of these that takes less time for its balls. */
        private Found better(Found one, Found other) {
            if (one == null || other == null) return one == null ? other : one;
            return other.seconds - worth * other.many < one.seconds - worth * one.many ? other : one;
        }

        /** Seconds from the end of a stroke to where the robot goes afterwards. */
        private double afterwards(Stroke last) {
            if (Double.isNaN(last.then)) last.then = afterwards(last.toX, last.toY, last.heading());
            return last.then;
        }

        /** The same from any place, where the intake looks in this direction. */
        private double afterwards(double fromX, double fromY, double looks) {
            double least = Double.MAX_VALUE;
            for (int i = 0; i < then.size(); i++) least = Math.min(least, straight(fromX, fromY, looks, then.get(i)));
            return then.isEmpty() ? 0 : least;
        }

        /** Seconds from there to a place, straight on. The robot turns first if its camera doesn't look that way. */
        private double straight(double fromX, double fromY, double looks, Pose to) {
            double dx = to.x - fromX, dy = to.y - fromY, inches = Math.sqrt(dx * dx + dy * dy), way = Math.atan2(dy, dx);
            if (plain) {
                double its = Double.isNaN(to.heading) ? Double.NaN : to.heading + intake.faces, least = Double.MAX_VALUE;
                for (int back = 0; back < 2; back++) {
                    double faces = way + back * Math.PI, most = Math.min(fastest, caution.fastest(intake.faces + back * Math.PI));
                    least = Math.min(least, turns(Math.abs(Angles.wrap(faces - looks))) + LONGER * drives(inches, 0, 0, most) + turnsTo(faces, its));
                }
                return least;
            }
            double turn = Angles.wrap(way - looks), slowly = Math.min(fastest, caution.fastest(turn + intake.faces));
            double faces = Double.isNaN(to.heading) ? Double.NaN : to.heading + intake.faces;
            double atOnce = both(LONGER * drives(inches, 0, 0, slowly), turnsTo(looks, faces));
            return Math.min(atOnce, turns(Math.abs(turn)) + both(LONGER * drives(inches, 0, 0, fastest), turnsTo(way, faces)));
        }

        /** Seconds to turn from one heading to another one, or 0 if that is not a number. */
        private double turnsTo(double from, double to) {
            return Double.isNaN(to) ? 0 : turns(Math.abs(Angles.wrap(to - from)));
        }

        /** The quickest ways, and only a few to the same balls. */
        private List<Way> best(List<Way> all) {
            Collections.sort(all);
            List<Way> best = new ArrayList<>();
            for (int i = 0; i < all.size() && best.size() < KEEPS; i++) {
                int same = 0;
                for (Way b : best) if (b.taken == all.get(i).taken) same++;
                if (same < SAME) best.add(all.get(i));
            }
            return best;
        }

        /** Adds the ways that go on from this one with one of these strokes. */
        private void goesOn(Way way, List<Stroke> next, List<List<Way>> ways) {
            for (int i = 0; i < next.size(); i++) {
                Stroke s = next.get(i);
                int more = s.takes & ~way.taken, many = way.many + Integer.bitCount(more);
                if ((more >> s.ball & 1) == 0 || many + Integer.bitCount(s.perhaps & ~way.taken) > most) continue;
                if (takesAnother(way.last, s, way.taken | more)) continue; // there is a stroke for that one, too
                double seconds = way.seconds + seconds(way.last, s);
                for (int k = 0; k < balls.size; k++) if ((more >> k & 1) != 0) seconds = Math.max(seconds, balls.comes[k]); // it may still roll
                int taken = way.taken | more, tooMany = many < most ? 0 : (s.close | s.beyond) & ~taken; // these must not get in any more
                if ((s.close & tooMany) != 0) seconds += ONE_MORE;
                ways.get(many).add(new Way(way, s, taken, many, seconds, tooMany != 0));
            }
        }

        // ---- About how long it takes ---------------------------------------------------------------------------------

        /** Seconds from the end of a stroke, or from where the robot is, until the end of the next one. */
        private double seconds(Stroke last, Stroke next) {
            if (plain) return rolls(last, next);
            double fromX = last == null ? x : last.toX, fromY = last == null ? y : last.toY, was = last == null ? heading : last.heading();
            double v = last == null ? speed : last.stops ? 0 : last.fastest();
            double vx = v * (last == null ? goesX : last.c), vy = v * (last == null ? goesY : last.s);
            double fast = next.fastest(), end = next.stops ? 0 : fast;
            if (isOn(next, fromX, fromY, was)) {
                double left = (next.toX - fromX) * next.c + (next.toY - fromY) * next.s;
                return drives(left, vx * next.c + vy * next.s, end, fastest) + next.costs;
            }
            double dx = next.fromX - fromX, dy = next.fromY - fromY, inches = Math.sqrt(dx * dx + dy * dy);
            double ux = inches < 1e-6 ? next.c : dx / inches, uy = inches < 1e-6 ? next.s : dy / inches;
            double onward = next.c * ux + next.s * uy, aside = Math.abs(next.s * ux - next.c * uy);
            double turning = Angles.wrap(next.heading() - was), turn = Math.abs(turning), turns = turns(turn);
            double most = Math.min(fastest, caution.fastest(Math.atan2(uy, ux) - was - turning / 2 + intake.faces));
            double drives = drives(inches, vx * ux + vy * uy, fast * Math.max(0, onward), most);
            drives += (Math.abs(vy * ux - vx * uy) + fast * aside) / (2 * push);
            double both = both(drives, turns);
            if (turn > TWIST * inches || vx * ux + vy * uy < v * Math.cos(BACK)) both += STOP;
            if (!isFree(fromX, fromY, next.fromX, next.fromY)) both += AROUND;
            return both + drives(next.length(), fast * Math.max(0, onward), end, fastest) + next.costs;
        }

        /** The same with plain wheels. The robot turns toward where the next stroke begins, or away from that, goes there, and turns again. */
        private double rolls(Stroke last, Stroke next) {
            double c = last == null ? looksX : last.c, s = last == null ? looksY : last.s, was = last == null ? heading : last.heading();
            double v = last == null ? speed * (goesX * c + goesY * s) : last.stops ? 0 : last.fastest(), end = next.stops ? 0 : next.fastest();
            if (isOn(next, last == null ? x : last.toX, last == null ? y : last.toY, was)) {
                double left = (next.toX - (last == null ? x : last.toX)) * next.c + (next.toY - (last == null ? y : last.toY)) * next.s;
                return drives(left, v, end, fastest) + next.costs;
            }
            double on = pivot * Math.cos(intake.faces), turn = Math.abs(Angles.wrap(next.heading() - was));
            double fromX = (last == null ? standsX : last.toX) + on * c, fromY = (last == null ? standsY : last.toY) + on * s;
            double rolls = last == null && speed > ROLLS ? speed / push : 0; // until it stands
            double toX = next.toX + on * next.c - fromX, toY = next.toY + on * next.s - fromY, left = toX * next.c + toY * next.s;
            if (left > 0 && Math.abs(toY * next.c - toX * next.s) < IN_LINE) {
                return rolls + bends(turn) + drives(left, turn < RollingRoute.ROLLS_ON ? Math.max(0, v) : 0, end, fastest) + next.costs;
            }
            double dx = next.fromX + on * next.c - fromX, dy = next.fromY + on * next.s - fromY, inches = Math.sqrt(dx * dx + dy * dy);
            double way = inches < TINY ? next.heading() : Math.atan2(dy, dx), least = Double.MAX_VALUE;
            for (int back = 0; back < 2; back++) {
                double looks = way + back * Math.PI;
                double first = Math.abs(Angles.wrap(looks - was)), second = Math.abs(Angles.wrap(next.heading() - looks));
                double begins = first < RollingRoute.ROLLS_ON ? Math.max(0, back == 0 ? v : -v) : 0;
                double ends = second < RollingRoute.ROLLS_ON && back == 0 ? next.fastest() : 0;
                double most = Math.min(fastest, caution.fastest(intake.faces + back * Math.PI));
                least = Math.min(least, bends(first) + drives(inches, begins, ends, most)
                        + bends(second) + drives(next.length(), ends, end, fastest));
            }
            if (!isFree(fromX, fromY, fromX + dx, fromY + dy)) least += AROUND;
            return rolls + least + next.costs;
        }

        /** Seconds to turn off so far: it rolls through a bend, or stops and turns on the spot. */
        private double bends(double turn) {
            return turn < RollingRoute.ROLLS_ON ? BENDS * turn : STOP + turns(turn);
        }

        /**
         * Whether another ball gets in between the end of a stroke, or where the robot is, and the beginning of the next one. Nobody has counted that
         * one, and the robot is too fast there. This is only about right, because the robot turns meanwhile.
         *
         * @param without these are in the robot already, or the next stroke takes them
         */
        private boolean takesAnother(Stroke last, Stroke next, int without) {
            double fromX = last == null ? x : last.toX, fromY = last == null ? y : last.toY;
            double c = next.c + (last == null ? looksX : last.c), s = next.s + (last == null ? looksY : last.s), both = Math.sqrt(c * c + s * s);
            if (plain) { // its intake looks where it goes
                c = next.fromX - fromX;
                s = next.fromY - fromY;
                both = Math.sqrt(c * c + s * s);
                if (both < TINY || (c * next.c + s * next.s) / both < LITTLE) return false;
            }
            if (!plain && both < 2 * LITTLE) return false;
            c /= both;
            s /= both;
            double dx = next.fromX - fromX, dy = next.fromY - fromY, on = dx * c + dy * s;
            if (on <= 0) return false;
            double slides = (dy * c - dx * s) / on; // so many inches to the left for each inch ahead
            for (int i = 0; i < balls.size; i++) {
                double toX = balls.x[i] - fromX, toY = balls.y[i] - fromY, ahead = toX * c + toY * s - intake.reach;
                if ((without >> i & 1) != 0 || ahead < 0 || ahead > on || balls.comes[i] > 0) continue;
                if (Math.abs(toY * c - toX * s - slides * ahead) < intake.half - Strokes.OFF) return true;
            }
            return false;
        }

        /** Whether the robot is on its way over the ball already. */
        private boolean isOn(Stroke next, double atX, double atY, double looks) {
            double dx = atX - next.fromX, dy = atY - next.fromY, on = dx * next.c + dy * next.s;
            return on > -BESIDE && on < next.length() && Math.abs(dy * next.c - dx * next.s) < BESIDE
                    && Math.abs(Angles.wrap(next.heading() - looks)) < NEARLY;
        }

        /** Whether nothing is near a straight line, however the robot turns there. */
        private boolean isFree(double x0, double y0, double x1, double y1) {
            double around = Math.hypot(intake.reach, intake.side);
            for (int i = 0; i < things.size(); i++) if (!things.get(i).isAwayFromLine(x0, y0, x1, y1, around)) return false;
            return true;
        }

        // ---- The way itself ------------------------------------------------------------------------------------------

        /** Puts the best of these ways together for real, and takes the quickest one. */
        private Found exactly(List<Way> ways) {
            Collections.sort(ways);
            Found best = null;
            List<Stroke> firsts = new ArrayList<>();
            int found = 0;
            for (int i = 0; i < ways.size() && found < EXACTLY && firsts.size() < TRIES; i++) {
                Way way = ways.get(i);
                List<Way> steps = way.steps();
                if (firsts.contains(steps.get(0).last)) continue; // it differs only later, and by then the robot looks for a new way anyway
                firsts.add(steps.get(0).last);
                Found its = found(steps, way.all);
                if (its == null) continue;
                found++;
                best = better(best, its);
            }
            return best;
        }

        /** The way with these strokes up to where the robot has to stop at a wall, or null if there is none. */
        private Found found(List<Way> steps, double all) {
            Found best = found(steps, all, 0, null);
            if (best == null) return null;
            // If it pushes away one of its own balls, it may help to go straight on earlier. Or it goes around all of them first.
            for (int i = 0; i < 2 && best.flaws > 0; i++) {
                List<Obstacle> its = new ArrayList<>(unwanted);
                its.addAll(WayToBalls.around(best.balls));
                best = better(best, found(steps, all, EARLIER, i == 0 ? null : finder.besides(its)));
            }
            return best;
        }

        /**
         * How many of these balls the robot barely gets, or pushes away with its frame before that.
         *
         * @param marks how many inches along the path each of them should be in, and which one it is
         * @param planned gets the places where they are then, seen from the intake
         */
        private int flaws(Path path, List<double[]> marks, double[][] planned) {
            boolean[] flaw = new boolean[planned.length];
            for (int i = 0; i < flaw.length; i++) {
                int its = (int) marks.get(i)[1];
                double[] at = planned[i] = atIntake(path, marks.get(i)[0], balls.x[its], balls.y[its]);
                flaw[i] = Math.abs(at[0]) > MOVED || Math.abs(at[1]) > intake.half - LEAST;
            }
            PathSample at = new PathSample();
            double before = 0, looks = heading;
            for (Path leg : path.legs()) {
                // It turns on the spot before each leg.
                Pose start = leg.start();
                double turn = Angles.wrap(start.heading + intake.faces - looks);
                int turns = (int) (Math.abs(turn) / TURNS_BY);
                for (int k = 0; k < turns; k++) {
                    // With plain wheels, its middle swings around the point that it turns around.
                    double faces = looks + turn * k / turns - intake.faces;
                    double atX = plain ? start.x + pivot * (Math.cos(start.heading) - Math.cos(faces)) : start.x;
                    double atY = plain ? start.y + pivot * (Math.sin(start.heading) - Math.sin(faces)) : start.y;
                    pushes(marks, before, atX, atY, looks + turn * k / turns, flaw);
                }
                for (double s = 0; s < leg.length(); s += CHECKS) {
                    leg.sample(s, at);
                    pushes(marks, before + s, at.x, at.y, at.heading + intake.faces, flaw);
                }
                before += leg.length();
                looks = leg.end().heading + intake.faces;
            }
            int all = 0;
            for (boolean its : flaw) if (its) all++;
            return all;
        }

        /**
         * Looks which balls a robot at (x, y) pushes away with its frame. It is so many inches along its path, and its intake looks in this
         * direction.
         */
        private void pushes(List<double[]> marks, double inches, double x, double y, double looks, boolean[] pushed) {
            double c = Math.cos(looks), s = Math.sin(looks);
            for (int i = 0; i < pushed.length; i++) {
                if (pushed[i] || marks.get(i)[0] < inches) continue;
                int its = (int) marks.get(i)[1];
                double dx = balls.x[its] - x, dy = balls.y[its] - y, ahead = dx * c + dy * s, aside = Math.abs(dy * c - dx * s);
                if (ahead > intake.reach - INSIDE && aside < intake.half) continue; // it gets in
                double outside = Math.hypot(Math.max(0, Math.abs(ahead) - intake.reach), Math.max(0, aside - intake.side));
                pushed[i] = outside < balls.radius[its] + TOUCHES;
            }
        }

        /**
         * @param earlier the robot begins to go straight on over a ball so many inches earlier than usual
         * @param to finds the way to the first ball, or null if the robot may go there directly
         */
        private Found found(List<Way> steps, double all, double earlier, WayFinder to) {
            if (plain) return rolls(steps, all, earlier, to, true);
            Route route = new Route(x, y, heading, intake.faces);
            double c = goesX, s = goesY;
            Way end = steps.get(0);
            for (int k = 0; k < steps.size() && (k == 0 || !end.last.stops); k++) {
                Stroke next = steps.get(k).last;
                if (!isOn(next, route.x(), route.y(), route.heading())) {
                    // The corner gets rounded, so it has to be a little behind the ball.
                    if (k > 0) route.goesTo(route.x() + BEHIND_IT * c, route.y() + BEHIND_IT * s, route.heading(), end.last.fastest());
                    boolean goesStraightOn = k > 0 && isOn(next, route.x(), route.y(), route.heading()); // the next one lies right behind this one
                    if (!goesStraightOn && !connects(route, next, earlier, c, s, k == 0, k == 0 ? to : null)) return null;
                }
                route.goesTo(next.toX, next.toY, next.heading(), next.fastest());
                int before = k == 0 ? 0 : steps.get(k - 1).taken;
                for (int i = 0; i < balls.size; i++) {
                    if (((next.takes & ~before) >> i & 1) == 0) continue;
                    // The robot has it once its intake is so far past it as past the ball that it aims at, when it is at the end of the stroke.
                    route.mark(i, Math.max(0, (balls.x[next.ball] - balls.x[i]) * next.c + (balls.y[next.ball] - balls.y[i]) * next.s));
                }
                c = next.c;
                s = next.s;
                end = steps.get(k);
            }
            Stroke last = end.last;
            int places = route.size(), later = steps.get(steps.size() - 1).many - end.many; // so many balls come after this path
            double on = last.stops || end.stops ? 0 : Strokes.ROLLS_ON;
            if (on > 0) route.goesTo(last.toX + on * c, last.toY + on * s, last.heading(), last.fastest());
            Path path = route.path();
            double others = path == null ? 0 : addOthers(path, route.marks());
            if (path != null && route.marks().size() > most && on > 0) {
                route.backTo(places); // it must not roll on
                path = route.path();
                if (path != null) others = addOthers(path, route.marks());
            }
            if (path == null || !fits(path)) return null;
            if (route.marks().size() > most) { // it is full before its last ball
                if (steps.size() == 1) return null; // these get in all at once
                Way less = steps.get(steps.size() - 2);
                return found(steps.subList(0, steps.size() - 1), less.seconds + afterwards(less.last), earlier, to);
            }
            return found(path, route.marks(), end, later, all, others);
        }

        /** The same with plain wheels. @param rollsOn whether it goes on a little after the last ball if there is room for that */
        private Found rolls(List<Way> steps, double all, double earlier, WayFinder to, boolean rollsOn) {
            RollingRoute route = new RollingRoute(from, pivot);
            double on = pivot * Math.cos(intake.faces);
            Way end = steps.get(0);
            for (int k = 0; k < steps.size() && (k == 0 || !end.last.stops); k++) {
                Stroke next = steps.get(k).last;
                if (!connects(route, next, earlier, k == 0, k == 0 ? to : null)) return null;
                route.straight(next.toX + on * next.c, next.toY + on * next.s, next.heading() - intake.faces, backward, next.fastest());
                int before = k == 0 ? 0 : steps.get(k - 1).taken;
                for (int i = 0; i < balls.size; i++) {
                    if (((next.takes & ~before) >> i & 1) == 0) continue;
                    route.mark(i, Math.max(0, (balls.x[next.ball] - balls.x[i]) * next.c + (balls.y[next.ball] - balls.y[i]) * next.s));
                }
                end = steps.get(k);
            }
            Stroke last = end.last;
            int later = steps.get(steps.size() - 1).many - end.many;
            double further = last.stops || end.stops || !rollsOn ? 0 : Strokes.ROLLS_ON;
            route.straight(last.toX + (on + further) * last.c, last.toY + (on + further) * last.s,
                    last.heading() - intake.faces, backward, last.fastest());
            Path path = route.path();
            double others = path == null ? 0 : addOthers(path, route.marks());
            if (path != null && route.marks().size() > most && further > 0) return rolls(steps, all, earlier, to, false); // it must not roll on
            if (path == null || !fits(path)) return null;
            if (route.marks().size() > most) { // it is full before its last ball
                if (steps.size() == 1) return null;
                Way less = steps.get(steps.size() - 2);
                return rolls(steps.subList(0, steps.size() - 1), less.seconds + afterwards(less.last), earlier, to, true);
            }
            return found(path, route.marks(), end, later, all, others);
        }

        /**
         * Goes to where a stroke begins, or to so many inches before that, unless the robot only has to turn before it goes straight on
         * over the ball.
         */
        private boolean connects(RollingRoute route, Stroke next, double earlier, boolean first, WayFinder by) {
            double on = pivot * Math.cos(intake.faces), looks = next.heading() - intake.faces;
            double dx = next.toX + on * next.c - route.x(), dy = next.toY + on * next.s - route.y(), left = dx * next.c + dy * next.s;
            Pose here = route.robot(), begins = new Pose(next.fromX - earlier * next.c, next.fromY - earlier * next.s, looks);
            boolean rolls = first && speed > ROLLS;
            double turn = Angles.wrap(looks - here.heading);
            if (around == null) around = unwanted.isEmpty() ? finder : finder.besides(unwanted);
            boolean isOn = left > 1 && Math.abs(dy * next.c - dx * next.s) < IN_LINE && (by == null || earlier == 0);
            if (isOn && rolls && goesX * looksX + goesY * looksY > 0 && Math.abs(turn) < NEARLY) return true;
            if (isOn && !rolls && around.canTurn(here, turn, true)) return true;
            double toX = begins.x + on * next.c, toY = begins.y + on * next.s;
            if (by == null && !rolls) {
                if (Math.hypot(toX - route.x(), toY - route.y()) < 1) return around.canTurn(here, turn, false);
                int way = around.straight(here, begins, true);
                if (way != 0) {
                    double goes = Math.atan2(toY - route.y(), toX - route.x());
                    route.straight(toX, toY, way > 0 ? goes : goes + Math.PI, way < 0, Double.MAX_VALUE);
                    return true;
                }
            }
            Path way = (by == null ? around : by).find(here, first ? velocity : Twist.ZERO, begins, model, tuning, volts);
            if (way == null) return isOn && !rolls && around.canTurn(here, turn, false);
            route.along(way);
            return true;
        }

        /** What comes out of that. @param later so many balls come after this path */
        private Found found(Path path, List<double[]> marks, Way end, int later, double all, double others) {
            Stroke last = end.last;
            double[][] times = PathFollower.forecast(path, model, tuning, volts);
            double[] its = times[times.length - 1];
            double first = turns(Math.abs(Angles.wrap(path.start().heading + intake.faces - heading)));
            while (marks.size() + later > most) marks.remove(marks.size() - 1);
            List<SeenBall> takes = new ArrayList<>();
            List<Double> at = new ArrayList<>();
            double waits = 0; // on the way, for balls that still roll
            int close = last.close; // those that may get in right after the last one
            for (double[] mark : marks) {
                close &= ~(1 << (int) mark[1]);
                takes.add(near.get((int) mark[1]));
                at.add(mark[0]);
                waits = Math.max(waits, balls.comes[(int) mark[1]] - first - when(path, times, mark[0]));
            }
            double[][] planned = new double[takes.size()][];
            int flaws = flaws(path, marks, planned);
            for (double[] each : planned) others += Strokes.costs(Math.abs(each[1]), intake.half);
            for (Way way = end; way.last != null; way = way.before) others += way.last.pushes + way.last.shallow;
            if (marks.size() == most && close != 0) others += ONE_MORE;
            double seconds = first + its[its.length - 1] + waits + last.waits() + all - end.seconds + FLAW * flaws + others;
            double more = seconds - afterwards(x, y, heading);
            return new Found(path, takes, at, planned, times, last.waits(), seconds, more, marks.size() + later, flaws);
        }

        /**
         * Adds the marks of other balls that get in on this path, although it wasn't made for them, and puts all of them in order. Returns what the
         * rest costs in seconds: those that may get in, and those that the robot pushes away.
         */
        private double addOthers(Path path, List<double[]> marks) {
            boolean[] done = new boolean[balls.size], maybe = new boolean[balls.size];
            for (double[] mark : marks) done[(int) mark[1]] = true;
            PathSample at = new PathSample();
            for (double inches = 0; inches <= path.length(); inches += CHECKS) {
                path.sample(inches, at);
                double c = Math.cos(at.heading + intake.faces), s = Math.sin(at.heading + intake.faces);
                for (int i = 0; i < done.length; i++) {
                    if (done[i] || balls.comes[i] > 0) continue;
                    double dx = balls.x[i] - at.x, dy = balls.y[i] - at.y, ahead = dx * c + dy * s, aside = Math.abs(dy * c - dx * s);
                    boolean isNear = ahead < intake.reach + balls.radius[i] + ALMOST && ahead > intake.reach - INSIDE;
                    if (isNear && aside < intake.half + BY_THE_WAY) maybe[i] = true;
                    if (ahead > intake.line || ahead < -intake.reach || aside > intake.side) continue;
                    done[i] = true; // it is in now, or the frame has pushed it away
                    if (ahead > intake.reach - INSIDE && aside < intake.half - Strokes.OFF) marks.add(new double[] {inches, i});
                }
            }
            marks.sort((a, b) -> Double.compare(a[0], b[0]));
            for (double[] mark : marks) done[(int) mark[1]] = maybe[(int) mark[1]] = false;
            double costs = 0;
            for (int i = 0; i < done.length; i++) costs += maybe[i] ? MAYBE : done[i] ? PUSHED * MAYBE : 0;
            return costs;
        }

        /** Whether the robot touches nothing on a path. Rounded corners are a little closer to what is inside of them. */
        private boolean fits(Path path) {
            PathSample at = new PathSample();
            Limits limits = new Limits(CLOSEST, AT_WALL, new Pose(x, y, heading), null, 0);
            for (double s = 0; s < path.length() + CHECKS; s += CHECKS) {
                path.sample(Math.min(s, path.length()), at);
                double looks = at.heading + intake.faces;
                if (limits.lacks(s, at.x, at.y, Math.cos(looks), Math.sin(looks)) > TINY) return false;
            }
            return true;
        }

        /** Whether the robot has to turn on the spot before it goes on to a place. */
        private boolean turnsThere(Route route, Pose to) {
            double turn = Math.abs(Angles.wrap(to.heading - route.heading()));
            return turn > NEARLY && turn > TWIST * Math.hypot(to.x - route.x(), to.y - route.y());
        }

        /**
         * Goes on to where a stroke begins, or to so many inches before that, around whatever is in between. Until now, the robot goes in the
         * direction (c, s).
         *
         * @param by finds the way, or null if a straight line will do
         */
        private boolean connects(Route route, Stroke next, double earlier, double c, double s, boolean first, WayFinder by) {
            int places = route.size();
            double before = route.length();
            Pose there = new Pose(route.x(), route.y(), route.heading());
            Pose to = new Pose(next.fromX - earlier * next.c, next.fromY - earlier * next.s, next.heading());
            if (by == null && Math.hypot(to.x - route.x(), to.y - route.y()) < LONG) {
                double off = turnsOff(c, s, to.x - route.x(), to.y - route.y());
                if (first && speed > ROLLS && (off > OFF_ITS_WAY || turnsThere(route, to))) {
                    double on = speed * speed / (2 * push);
                    route.goesTo(x + on * c, y + on * s, heading, Double.MAX_VALUE);
                }
                if (off > BACK && (!first || speed > ROLLS)) route.stops();
                if (turnsThere(route, to)) route.turnsTo(to.heading);
                if (!isOn(next, route.x(), route.y(), route.heading())) route.goesTo(to.x, to.y, to.heading, Double.MAX_VALUE);
                Pose end = new Pose(route.x(), route.y(), route.heading());
                if (route.size() == places || route.fits(places, new Limits(ROOM, ROOM, there, end, route.length() - before))) return true;
                route.backTo(places);
            }
            Pose here = first ? from : new Pose(there.x, there.y, there.heading - intake.faces);
            if (around == null) around = unwanted.isEmpty() ? finder : finder.besides(unwanted);
            Pose begins = new Pose(to.x, to.y, to.heading - intake.faces);
            Path way = (by == null ? around : by).find(here, first ? velocity : Twist.ZERO, begins, model, tuning, volts);
            if (way == null) return false;
            PathSample at = new PathSample();
            way.sample(0, at);
            if (!first && turnsOff(c, s, at.tx, at.ty) > BACK) route.stops();
            route.along(way);
            return true;
        }

        /** The angle between two directions. */
        private double turnsOff(double c, double s, double dx, double dy) {
            return Math.abs(Math.atan2(c * dy - s * dx, c * dx + s * dy));
        }

        /** How far the robot stays away from everything on a part of its way. A ball that it must not take only has to stay away from its intake. */
        private final class Limits implements Turning.Room {
            private final Surroundings.Limits limits;
            private final double most, length;
            private final double[] start, goal; // inches to each of these balls

            /** @param goal where the part ends, or null if it doesn't matter how close the robot is to something there */
            Limits(double most, double atWall, Pose start, Pose goal, double length) {
                double[] end = goal == null ? null : surroundings.each(goal);
                limits = surroundings.new Limits(most, atWall, AWAY, surroundings.each(start), end, length);
                this.most = most;
                this.length = length;
                this.start = toBalls(start);
                this.goal = goal == null ? null : toBalls(goal);
            }

            private double[] toBalls(Pose there) {
                double[] all = new double[others.size];
                for (int i = 0; i < all.length; i++) all[i] = toBall(i, there.x, there.y, Math.cos(there.heading), Math.sin(there.heading));
                return all;
            }

            private double toBall(int i, double x, double y, double c, double s) {
                return toIntake(x, y, c, s, others.x[i], others.y[i]) - others.radius[i];
            }

            @Override
            public double lacks(double on, double x, double y, double c, double s) {
                double lacks = limits.lacks(on, x, y, c, s);
                for (int i = 0; i < start.length; i++) {
                    double needs = Math.min(most, start[i] + AWAY * on);
                    if (goal != null) needs = Math.min(needs, goal[i] + AWAY * (length - on));
                    lacks = Math.max(lacks, needs - toBall(i, x, y, c, s));
                }
                return lacks;
            }
        }
    }

    /** After how many seconds the robot is so many inches along a path, if it is at the stored points of each leg at these times. */
    private static double when(Path path, double[][] times, double inches) {
        double before = 0;
        for (int k = 0; k < times.length; k++) {
            Path leg = path.legs().get(k);
            if (inches < before + leg.length() || k + 1 == times.length) {
                double[] its = times[k];
                return its[Math.max(0, Math.min(its.length - 1, (int) Math.round((inches - before) / leg.step())))];
            }
            before += leg.length();
        }
        return 0;
    }

    /** Seconds for a straight line, no faster than {@code most}. At its start, the robot may still go the other way. */
    private double drives(double inches, double before, double after, double most) {
        double seconds = 0;
        if (before < 0) {
            seconds = -before / push;
            inches += before * before / (2 * push);
            before = 0;
        }
        inches = Math.max(0, inches);
        double top = Math.max(Math.max(before, after), Math.min(most, Math.sqrt(push * inches + (before * before + after * after) / 2)));
        double rest = inches - (2 * top * top - before * before - after * after) / (2 * push);
        // Where that is too short to get slower, it gets too far, and has to come back.
        return seconds + (2 * top - before - after) / push + (rest > 0 ? rest / top : Math.sqrt(-rest / push));
    }

    /** Seconds for driving and turning at once. */
    private static double both(double drives, double turns) {
        return Math.max(drives, turns) + BOTH * Math.min(drives, turns);
    }

    private double turns(double radians) {
        double top = Math.max(1e-6, Math.min(turnsFastest, Math.sqrt(turnPush * radians)));
        return radians / top + top / turnPush;
    }
}
