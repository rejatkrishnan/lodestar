package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

/**
 * Remembers where other robots are, how they move, and where they will be soon.
 *
 * <p>It only knows what a {@link RobotWatcher} has seen and what the robot has bumped into. A robot that was
 * never in view is not here.
 */
public final class Traffic {
    /** Half the size of a robot nobody has measured. The biggest one allowed is 18 inches square. */
    public static final double RADIUS = 9.5;

    /** Faster than this, no robot goes, in in/s. */
    private static final double FASTEST = 80;

    /**
     * Nobody knows how fast a robot is when it is seen first. Most are slower than the first number, in in/s. Within a second, its speed changes by
     * the second one, by chance. And one that is parked is not always seen at the same place. In a second, that may change by so many inches.
     */
    private static final double MAY_MOVE = 25, CHANGES = 45, DRIFTS = 1;

    /** So many inches behind its near side is its middle, on average. */
    private static final double HALF = NearSide.HALF;

    /** A robot that is so many inches or radians away from where it could have driven has found out that it is somewhere else. */
    private static final double JUMPS = 6, TURNS = 0.2, SPINS = 12;

    /**
     * Nobody knows where a robot is that hasn't been seen for so many seconds. That is sooner for one that moves than for one that seems to stand
     * there, and latest for one that is surely parked. The last one is for a robot that this one ran into.
     */
    private static final double FORGET_MOVING = 2, FORGET_STANDING = 5, FORGET_PARKED = 15, FORGET_BUMP = 6;

    /** What is seen within so many inches of a robot is that robot. */
    private static final double NEAR = 16;

    /**
     * The place of a robot is known well when it is off by no more than so many inches, as far as anybody can tell. Then, whatever is further beside
     * it than the second number is somebody else.
     */
    private static final double WELL = 1.6, BESIDE_IT = 8;

    /** A place belongs to a robot whose middle is no further away than so many inches. A robot is in a picture if so many inches of it are. */
    private static final double ITS = 13.5, LITTLE = 3.5;

    /** Two things in a picture that are closer together than so many inches are parts of one robot. The same for two that it remembers. */
    private static final double PARTS = 11;

    /** A robot that should be in the picture and was in none for so many seconds has left. One picture can miss it. */
    private static final double GONE = 0.35;

    /**
     * How far off a sighting is: so many inches, and so much more for the square of the distance, because then a pixel is more of the floor.
     * And to the side by this share of the distance.
     */
    private static final double OFF = 1, FURTHER_OFF = 0.0008, TO_THE_SIDE = 0.02;

    /** Nobody knows better than by so many seconds when a picture was taken. While this robot turns, everything in it is that much further aside. */
    private static final double LATE = 0.015;

    /**
     * What is seen within so many inches of a wall, or of something else that is known, is part of the field. But a camera that points a degree too
     * low sees a far wall many inches too near. So something may be the wall if it is one when it is further away by this share of the distance,
     * for each inch of the distance. Anything else that is known may also be nearer than it seems. That goes by the third number, but never for more
     * than so many inches, because a robot may stand in front of it.
     */
    private static final double AT_WALL = 4, TOO_NEAR = 0.004, SEEMS_OFF = 0.002, MOST_OFF = 9;

    /** What passes within so many inches of a leg that leans may be that leg, and so much more for each inch that this is away. */
    private static final double LEG = 1.6, LEG_FURTHER = 0.035;

    /** A wall that is further away than so many inches is of no use to a camera. And what is within so many inches of a line may stand in it. */
    private static final double FURTHEST_WALL = 150, BESIDE = 3;

    /** Nobody knows exactly where somebody stands that the robot has run into. So up to so many inches away, it may still touch them. */
    private static final double TOUCHES = 3;

    /** The middles of two robots are never closer than so many inches. */
    private static final double TOUCHING = 14;

    /**
     * When the camera can't see its lower end, it is no further away than where the picture begins, give or take so many inches. It is less and
     * less likely then that it still comes closer, or goes away. In so many seconds.
     */
    private static final double AT_MOST = 2, STOPS = 0.3;

    /** One that stands somewhere when it is seen first has probably stood there for so many seconds. */
    private static final double SEEMS_TO_STAND = 1;

    /** One other robot, in inches on the field and inches per second. Either it is parked, or it moves. */
    public static final class Other extends Moving {
        double seen, first, age, stoodSince;
        int times;
        boolean bump;

        Other() {
            super(Guess.stands(DRIFTS, 0), Guess.moves(MAY_MOVE, CHANGES, FASTEST, 0));
        }

        /**
         * Whether a picture shows none of its ends, but where it stands is known well. Then another one may stand beside it, and look like a part of
         * it. So such a picture only tells how far away it is.
         */
        boolean mayHaveMoreBeside(Spot s) {
            return s.covers > 0 && isKnownWell(s);
        }

        /** Whether it stands there, and this robot knows well where that is, at right angles to where the camera sees something. */
        boolean isKnownWell(Spot s) {
            return still() && stands.unsure(-s.uy, s.ux) < WELL * WELL;
        }

        /** A camera sees it there. The last time was so many seconds ago. */
        void isAt(Spot s, double dt) {
            if (mayHaveMoreBeside(s)) {
                double ux = stands.x - s.lensX, uy = stands.y - s.lensY, its = Math.max(1, Math.hypot(ux, uy));
                ux /= its;
                uy /= its;
                double further = s.further(stands.x, stands.y);
                for (Guess g : new Guess[] {goes, stands}) {
                    if (Double.isNaN(further)) break;
                    double off = its + further - g.from(s.lensX, s.lensY, ux, uy);
                    g.isFurther(ux, uy, s.orNearer ? Math.min(0, off) : off, s.off);
                }
                // Nobody can tell whether it goes to the side, so it doesn't.
                goes.isFurther(-uy, ux, stands.from(goes.x, goes.y, -uy, ux), WELL);
                decides(0);
                return;
            }
            double fits = 0;
            for (Guess g : new Guess[] {goes, stands}) {
                double likely = 0, along = g.from(s.fromX, s.fromY, s.ux, s.uy), further = s.away - along;
                if (!s.orNearer) {
                    likely = g.isFurther(s.ux, s.uy, further, s.off);
                } else {
                    if (further < -Traffic.AT_MOST) g.isFurther(s.ux, s.uy, further, Traffic.AT_MOST);
                    g.slowsDown(s.ux, s.uy, Math.exp(-dt / STOPS));
                }
                double left = (s.fromY - g.y) * s.ux - (s.fromX - g.x) * s.uy, over = Math.max(0, Math.abs(left) - s.anywhere(along));
                if (over > 0 || s.covers == 0) likely += g.isFurther(-s.uy, s.ux, Math.copySign(over, left), s.aside);
                fits += g == goes ? likely : -likely;
                staysAway(g, s.me, s.ux, s.uy);
            }
            decides(fits);
        }

        /** It is never closer than this robot is large. */
        private static void staysAway(Guess g, Pose me, double ux, double uy) {
            if (Math.hypot(g.x - me.x, g.y - me.y) >= TOUCHING) return;
            g.x = me.x + TOUCHING * ux;
            g.y = me.y + TOUCHING * uy;
        }

        /** Whether it has been seen for so long that it is surely parked. */
        boolean isParked() {
            return surelyStands();
        }

        /** For how many seconds it has been standing where it is, or 0 if it moves. The longer that is, the longer it will probably stay there. */
        double standsFor(double now) {
            return still() ? Math.max(0, now - stoodSince) : 0;
        }

        /** Half its size in inches, as far as anybody can tell. */
        public double radius() {
            return RADIUS;
        }

        /** Seconds since it was seen last. */
        public double age() {
            return age;
        }

        /** Where it will be along x and y so many seconds from now, see {@link Traffic#predict}. */
        double xIn(double now, double seconds) {
            return x + vx * goesOn(now, seconds);
        }

        double yIn(double now, double seconds) {
            return y + vy * goesOn(now, seconds);
        }

        private double goesOn(double now, double seconds) {
            return still() ? 0 : Math.min(0.3, Math.max(0, now - seen)) + 0.7 * (1 - Math.exp(-seconds / 0.7));
        }

        /** Seconds to remember it without seeing it. */
        double lasts() {
            if (bump) return FORGET_BUMP;
            if (!sure()) return 0.4;
            return isParked() ? FORGET_PARKED : still() ? FORGET_STANDING : FORGET_MOVING;
        }

        /** True once it has been seen often enough to be believed. One picture can be wrong. */
        public boolean sure() {
            return bump || times >= 3;
        }
    }

    private final List<Other> others = new ArrayList<>();
    private final List<Obstacle> known;
    private final List<Solid> leaning = new ArrayList<>();
    private final double wall;
    private final double[][] past = new double[64][4];
    private int written;
    private boolean lost;
    private double now;
    private double asked = Double.NaN, thenCos, thenSin;
    private Pose then;
    private final List<RobotSighting> sightings = new ArrayList<>();
    private final SeenBalls balls;
    private List<BallKind> kinds = Collections.emptyList();
    private Intake intake;
    private boolean wantsBalls, hasCameras;
    private BooleanSupplier takesBalls = () -> true, givesBack = () -> false;
    private boolean counts; // somebody has said when the intake runs

    /** So many balls were in the robot when the last autonomous ended, and when that was. */
    private static int left;
    private static double leftAt = Double.NEGATIVE_INFINITY;
    final RobotWatcher.Field field = new RobotWatcher.Field() {
        @Override
        public boolean contains(double time, double ahead, double left) {
            return isField(time, ahead, left);
        }

        @Override
        public boolean mayBeWall(double time, double ahead, double left) {
            remember(time);
            return Traffic.this.mayBeWall(then, thenX(ahead, left), thenY(ahead, left));
        }

        @Override
        public boolean leansThere(double time, CameraMount camera, double ahead, double left) {
            return Traffic.this.leansThere(time, camera, ahead, left);
        }

        @Override
        public boolean isRobot(RobotSighting s) {
            remember(s.time);
            int half = s.side.places() / 2;
            if (!s.isWide() || half == 0) return isRobotAt(s.ahead, s.left);
            // It may be two walls that meet in a corner.
            return isRobotAt(s.side.ahead(half / 2), s.side.left(half / 2)) || isRobotAt(s.side.ahead(half + half / 2), s.side.left(half + half / 2));
        }

        private boolean isRobotAt(double ahead, double left) {
            double x = thenX(ahead, left), y = thenY(ahead, left);
            return !Traffic.this.mayBeWall(then, x, y) && !isField(then, x, y);
        }

        @Override
        public Pose robotAt(double time) {
            return lost || written == 0 ? null : at(time);
        }

        @Override
        public List<BallKind> balls() {
            return wantsBalls ? kinds : Collections.emptyList();
        }

        @Override
        public double wallBehind(double x, double y, double ux, double uy) {
            return Traffic.this.wallBehind(x, y, ux, uy);
        }
    };
    private final SeenFloor floor = new SeenFloor(this, others);

    /** @param known things that never move, which are not robots */
    public Traffic(List<Obstacle> known, double wall) {
        this(known, Collections.emptyList(), wall);
    }

    /** @param solids what stands on the field as it really is. Of these, it only needs the ones that lean */
    public Traffic(List<Obstacle> known, List<Solid> solids, double wall) {
        this.known = known;
        this.wall = wall;
        balls = new SeenBalls(known, wall);
        for (Solid s : solids) if (s.leans()) leaning.add(s);
    }

    /** Takes in what is new, and where this robot is. The robot calls this in every loop. */
    public void look(List<RobotWatcher> watchers, double time, Pose pose) {
        look(watchers, time, pose, false);
    }

    /** @param isLost whether nobody has said where this robot is, and no camera has found out */
    public synchronized void look(List<RobotWatcher> watchers, double time, Pose pose, boolean isLost) {
        lost = isLost;
        hasCameras = !watchers.isEmpty();
        here(time, pose);
        for (int i = 0; i < watchers.size(); i++) {
            sightings.clear();
            if (!watchers.get(i).collect(sightings, field)) continue;
            floor.picture(watchers.get(i), time);
            see(sightings, watchers.get(i), time);
            BallPicture seen = watchers.get(i).balls();
            if (seen != null) balls.see(seen, at(seen.time), LATE * turning(seen.time), others);
        }
        floor.look(time, pose);
        balls.takes(takesBalls.getAsBoolean(), givesBack.getAsBoolean());
        balls.look(time, pose, others);
    }

    /**
     * Tells it how large this robot is, in inches. A ball that it drives over is gone, and nobody else stands where it is.
     *
     * @param intake where balls get into it
     */
    public synchronized void robotIs(double length, double width, Intake intake) {
        this.intake = intake;
        balls.robotIs(length, width, intake);
        floor.robotIs(length, width);
    }

    /** Tells it which balls the cameras have to look for. */
    public synchronized void looksForBalls(List<BallKind> all) {
        kinds = all;
        if (!all.isEmpty()) balls.looksFor(all.get(0));
    }

    /** The balls on the floor. The cameras begin to look for them when somebody asks the first time. */
    public synchronized List<SeenBall> balls() {
        wantsBalls = true;
        return balls.all();
    }

    /** The same, but the cameras don't begin to look for them because of that. For somebody who only shows them. */
    public synchronized List<SeenBall> ballsSoFar() {
        return balls.all();
    }

    /** Where balls get into this robot. */
    public synchronized Intake intake() {
        return intake;
    }

    /**
     * Tells it when the intake runs. Otherwise the robot only pushes the balls that lie in front of it, and doesn't count them. Without this, it
     * always counts them. The driver control and the autonomous of this season say it by themselves.
     *
     * <pre>{@code robot.traffic().takesBallsWhen(() -> robot.intake.power() > 0);}</pre>
     */
    public synchronized void takesBallsWhen(BooleanSupplier intakeRuns) {
        takesBalls = intakeRuns;
        counts = true;
    }

    /** Tells it when the intake turns backward, so that balls get out again. */
    public synchronized void givesBallsBackWhen(BooleanSupplier turnsBackward) {
        givesBack = turnsBackward;
    }

    /** A sensor in the robot that sees balls. */
    public interface BallSensor {
        /** @param soon false if no ball gets in or out at the moment, so that nobody has to ask the sensor for that */
        boolean sees(boolean soon);

        /** @param wrong what is wrong with it, as the rest of a sentence that begins with its name, or null if all is well again */
        default void seems(String wrong) {}
    }

    /**
     * Tells it that a sensor in the robot sees balls. Then it counts them exactly, which a camera can't. The robot does that by itself for each
     * {@code Sensor} that says so in Robot.java.
     *
     * @param place the number of the ball that covers it, 1 being the one that is launched first. Or 0 if each ball passes it on its way in
     */
    public synchronized void countsWith(BallSensor sensor, int place) {
        balls.inside().add(sensor, place);
    }

    /** Whether the cameras look for balls. */
    public synchronized boolean looksForBalls() {
        return wantsBalls && hasCameras;
    }

    /** The balls that got into this robot since the last {@link #emptied}, as far as the cameras and the sensors in the robot can tell. */
    public synchronized List<SeenBall> inside() {
        return balls.inside().all();
    }

    /** How many these are. */
    public synchronized int holds() {
        return balls.inside().size();
    }

    /** The same if a sensor in the robot can tell for sure, or -1. */
    public synchronized int surelyHolds() {
        return balls.inside().surely();
    }

    /** Whether this robot has sensors that count balls. */
    public synchronized boolean hasBallSensors() {
        return balls.inside().hasSensors();
    }

    /**
     * Whether {@link #holds} may be wrong for longer, because this robot has only counted the balls on their way in. If a sensor sees them where they
     * are now, it isn't.
     */
    public synchronized boolean mayHaveMiscounted() {
        return !balls.inside().placesKnow();
    }

    /** Whether a ball is just passing a sensor, or a sensor will tell in a moment if the last ball has got to its place in the robot. */
    public synchronized boolean ballArrives() {
        return balls.inside().waits();
    }

    /** Somebody knows how many balls are in this robot, for example because it begins with them. */
    public synchronized void hasInside(int howMany) {
        balls.inside().has(howMany);
    }

    /** For internal use: an autonomous ends. If its program has counted the balls in the robot, driver control goes on with that. */
    public synchronized void leavesBalls() {
        if (!counts) return;
        left = holds();
        leftAt = Clock.SYSTEM.seconds();
    }

    /** For internal use: goes on with the balls that the last autonomous has left in the robot, unless that is older than so many seconds. */
    public void resume(double seconds) {
        if (Clock.SYSTEM.seconds() - leftAt <= seconds) hasInside(left);
        leftAt = Double.NEGATIVE_INFINITY; // the next program doesn't have them any more
    }

    /** This robot has launched all of its balls, or somebody has taken them out. */
    public synchronized void emptied() {
        balls.inside().emptied();
    }

    /** This robot has launched so many balls. */
    public synchronized void launched(int howMany) {
        balls.inside().launched(howMany);
    }

    /** The intake has turned backward, and so many balls got out again. */
    public synchronized void spatOut(int howMany) {
        balls.inside().spatOut(howMany);
    }

    /** The robot stands in front of a wall, and has done that for a while with its intake on, to get this ball. So it has it now if that is there. */
    public synchronized void stoodBefore(SeenBall ball, Pose here) {
        balls.stoodBefore(ball, now, here);
    }

    /** Tells for a place on the field whether something is so there. */
    public interface Where {
        boolean isIt(double x, double y);
    }

    /**
     * From where the robot should look for balls next, because no camera has looked there for the longest time. The best place comes first, and the
     * list is empty if there is nothing new to see anywhere. That takes a while, so it only takes in here what it needs. Whoever asks what this
     * returns finds the places, also on another thread.
     *
     * @param stands where the robot can stand, and turn
     * @param plain whether the robot has plain wheels, so that it only turns where it stands
     */
    public synchronized Supplier<List<Pose>> looksForBallsNext(Pose here, Where stands, boolean plain) {
        return kinds.isEmpty() ? Collections::emptyList : balls.looksNext(now, here, stands, plain);
    }

    /** The same for a robot with mecanum wheels. */
    public Supplier<List<Pose>> looksForBallsNext(Pose here, Where stands) {
        return looksForBallsNext(here, stands, false);
    }

    /** Which floor the cameras have seen lately. */
    public SeenFloor floor() {
        return floor;
    }

    /** Remembers where this robot is, because pictures arrive late. */
    synchronized void here(double time, Pose pose) {
        now = time;
        asked = Double.NaN;
        if (written > 0 && jumps(past[(written - 1) % past.length], time, pose)) {
            others.clear();
            floor.forget();
            balls.forget();
            written = 0;
        }
        double[] p = past[written++ % past.length];
        p[0] = time;
        p[1] = pose.x;
        p[2] = pose.y;
        p[3] = pose.heading;
        for (int i = others.size() - 1; i >= 0; i--) {
            Other o = others.get(i);
            o.age = Math.max(0, time - o.seen);
            if (o.age > o.lasts()) others.remove(i);
        }
    }

    /** Whether this robot can't have driven so far since then. So it has found out that it is somewhere else. */
    private static boolean jumps(double[] before, double time, Pose pose) {
        double inches = Math.max(Math.abs(pose.x - before[1]), Math.abs(pose.y - before[2])), dt = Math.max(0, time - before[0]);
        return inches > JUMPS + FASTEST * dt || Math.abs(Angles.wrap(pose.heading - before[3])) > TURNS + SPINS * dt;
    }

    private Pose at(double time) {
        int best = 0;
        for (int i = 1; i < Math.min(written, past.length); i++) {
            if (Math.abs(past[i][0] - time) < Math.abs(past[best][0] - time)) best = i;
        }
        double[] p = past[best];
        return new Pose(p[1], p[2], p[3]);
    }

    /** Is a spot that was seen at some time part of the field? See {@link RobotWatcher.Field}. */
    boolean isField(double time, double ahead, double left) {
        remember(time);
        return isField(then, thenX(ahead, left), thenY(ahead, left));
    }

    /** Whether something at a place, which this robot sees from here, may be a part of the field that is a little nearer or further away. */
    private boolean isField(Pose me, double x, double y) {
        if (Math.max(Math.abs(x), Math.abs(y)) > wall - AT_WALL) return true;
        double dx = x - me.x, dy = y - me.y, away = Math.sqrt(dx * dx + dy * dy), off = Math.min(SEEMS_OFF * away, MOST_OFF / Math.max(1, away));
        for (int i = 0; i < known.size(); i++) {
            if (!known.get(i).isAwayFromLine(x - off * dx, y - off * dy, x + off * dx, y + off * dy, AT_WALL)) return true;
        }
        return false;
    }

    /** See {@link RobotWatcher.Field#leansThere}. */
    private boolean leansThere(double time, CameraMount camera, double ahead, double left) {
        remember(time);
        double lensX = thenX(camera.forward, camera.left), lensY = thenY(camera.forward, camera.left);
        for (int i = 0; i < leaning.size(); i++) {
            Solid s = leaning.get(i);
            double near = LEG + LEG_FURTHER * Math.hypot(s.x - lensX, s.y - lensY);
            if (s.from(lensX, lensY, camera.up, thenX(ahead, left), thenY(ahead, left), near) < near) return true;
        }
        return false;
    }

    /** See {@link RobotWatcher.Field#wallBehind}. This only reads what never changes. */
    private double wallBehind(double x, double y, double ux, double uy) {
        double alongX = Math.abs(ux) < 1e-9 ? Double.POSITIVE_INFINITY : (Math.copySign(wall, ux) - x) / ux;
        double alongY = Math.abs(uy) < 1e-9 ? Double.POSITIVE_INFINITY : (Math.copySign(wall, uy) - y) / uy, away = Math.min(alongX, alongY);
        if (!(away > 0 && away < FURTHEST_WALL)) return Double.NaN;
        for (int i = 0; i < known.size(); i++) if (!known.get(i).isAwayFromLine(x, y, x + away * ux, y + away * uy, BESIDE)) return Double.NaN;
        return away;
    }

    /** Where this robot was at some time. It asks about many places in the same picture. */
    private void remember(double time) {
        if (time == asked) return;
        asked = time;
        then = at(time);
        thenCos = Math.cos(then.heading);
        thenSin = Math.sin(then.heading);
    }

    /** Where a place was on the field that this robot saw so many inches ahead and to the left. */
    private double thenX(double ahead, double left) {
        return then.x + ahead * thenCos - left * thenSin;
    }

    private double thenY(double ahead, double left) {
        return then.y + ahead * thenSin + left * thenCos;
    }

    /** Whether something at a place, which this robot sees from here, may be a wall. */
    private boolean mayBeWall(Pose me, double x, double y) {
        double dx = x - me.x, dy = y - me.y, further = 1 + TOO_NEAR * Math.sqrt(dx * dx + dy * dy);
        return Math.max(Math.abs(me.x + further * dx), Math.abs(me.y + further * dy)) > wall - AT_WALL;
    }

    /** The same for a robot whose middle is there. Nobody would notice it, because it looks like the wall behind it. */
    boolean looksLikeWall(Pose me, double x, double y) {
        double dx = x - me.x, dy = y - me.y, near = Math.max(0, 1 - HALF / Math.max(1, Math.sqrt(dx * dx + dy * dy)));
        return mayBeWall(me, me.x + near * dx, me.y + near * dy);
    }

    /** Something in a picture, and where its middle is, as far as anybody can tell. See {@link RobotSighting}. */
    private static final class Spot {
        final Pose me;
        final NearSide side;
        private final double cos, sin;
        final double fromX, fromY, lensX, lensY; // where the line to its middle begins, and the camera
        final double x, y, ux, uy, away; // the middle, the direction of that line, and how many inches along it
        double off, aside; // how far off that may be, along the line and beside it
        final double covers; // if it goes on to both sides, so many inches of it are in the picture. Otherwise 0
        final boolean orNearer; // whether it may also be nearer
        Other its;

        Spot(Pose me, RobotSighting s) {
            this.me = me;
            side = s.side;
            cos = Math.cos(me.heading);
            sin = Math.sin(me.heading);
            fromX = onFieldX(side.fromAhead, side.fromLeft);
            fromY = onFieldY(side.fromAhead, side.fromLeft);
            lensX = onFieldX(s.lensAhead, s.lensLeft);
            lensY = onFieldY(s.lensAhead, s.lensLeft);
            x = onFieldX(side.middleAhead, side.middleLeft);
            y = onFieldY(side.middleAhead, side.middleLeft);
            away = Math.max(1, Math.hypot(x - fromX, y - fromY));
            ux = (x - fromX) / away;
            uy = (y - fromY) / away;
            covers = s.onLeft && s.onRight ? s.width : 0;
            orNearer = side.orNearer;
        }

        private double onFieldX(double ahead, double left) {
            return me.x + ahead * cos - left * sin;
        }

        private double onFieldY(double ahead, double left) {
            return me.y + ahead * sin + left * cos;
        }

        /** Where one of the places on its near side is on the field. */
        double x(int i) {
            return onFieldX(side.ahead(i), side.left(i));
        }

        double y(int i) {
            return onFieldY(side.ahead(i), side.left(i));
        }

        /**
         * If it goes on to both sides, its middle may be anywhere within so many inches from the middle of what is in the picture.
         *
         * @param along how many inches away it is thought to be, because it is smaller if it is nearer than the picture shows
         */
        double anywhere(double along) {
            return covers == 0 ? 0 : Math.max(0, HALF - covers / 2 * (orNearer ? Math.max(0, Math.min(1, along / away)) : 1));
        }

        /** How many inches it is away from where another robot should be by then. */
        double from(Other o, double time) {
            if (o.mayHaveMoreBeside(this)) {
                double further = further(o.stands.x, o.stands.y);
                return Double.isNaN(further) ? Double.MAX_VALUE : Math.abs(further);
            }
            double dt = Math.max(0, Math.min(1, time - o.seen));
            if (Math.min(beside(o.stands, 0), beside(o.goes, dt)) > BESIDE_IT && o.isKnownWell(this)) return Double.MAX_VALUE;
            return Math.min(from(o.stands, 0), from(o.goes, dt));
        }

        /**
         * How many inches further away a robot seems to be that stands about there, going by the places right in front of it. NaN if there are none.
         * What is much nearer or further away belongs to somebody else.
         */
        double further(double itsX, double itsY) {
            double dx = itsX - lensX, dy = itsY - lensY, its = Math.max(1, Math.hypot(dx, dy)), begins = Double.MAX_VALUE;
            for (int i = 0; i < side.places(); i++) {
                double px = x(i) - lensX, py = y(i) - lensY;
                double away = (px * dx + py * dy) / its, isOff = Math.abs(away + HALF - its);
                if (Math.abs(px * dy - py * dx) / its < HALF && (isOff < HALF || side.isNearer(i) && away > its)) begins = Math.min(begins, away);
            }
            return begins == Double.MAX_VALUE ? Double.NaN : orNearer ? Math.min(0, begins + HALF - its) : begins + HALF - its;
        }

        private double from(Guess g, double dt) {
            double along = (g.x + g.vx * dt - fromX) * ux + (g.y + g.vy * dt - fromY) * uy;
            // If nobody sees how far away it is, it may be anywhere up to there.
            double beyond = orNearer && along < away ? Math.min(0, along) : along - away;
            return Math.hypot(beyond, beside(g, dt));
        }

        /** The same, but only at right angles to where the camera sees something. */
        private double beside(Guess g, double dt) {
            double dx = g.x + g.vx * dt - fromX, dy = g.y + g.vy * dt - fromY;
            return Math.max(0, Math.abs(dx * uy - dy * ux) - anywhere(dx * ux + dy * uy));
        }

        /** Whether it hides somebody who stands at a place. */
        boolean hides(double placeX, double placeY) {
            double px = placeX - lensX, py = placeY - lensY, far = Math.hypot(px, py), mx = x - lensX, my = y - lensY;
            return (mx * px + my * py) / far < far && Math.abs(mx * py - my * px) / far < HALF && mx * px + my * py > 0;
        }
    }

    private void spots(RobotSighting s, List<Spot> out) {
        if (!field.isRobot(s)) return;
        Spot spot = new Spot(at(s.time), s);
        double range = Math.hypot(s.ahead - s.lensAhead, s.left - s.lensLeft);
        spot.aside = OFF + (TO_THE_SIDE + LATE * turning(s.time)) * range + s.side.beside;
        spot.off = OFF + FURTHER_OFF * range * range + s.side.along;
        out.add(spot);
    }

    /** How fast this robot turned then, in rad/s. */
    private double turning(double time) {
        return Math.abs(Angles.wrap(at(time + 0.02).heading - at(time - 0.02).heading)) / 0.04;
    }

    /** Takes in one picture. */
    synchronized void see(List<RobotSighting> sightings, RobotWatcher from, double now) {
        List<Spot> spots = new ArrayList<>();
        for (int i = 0; i < sightings.size(); i++) spots(sightings.get(i), spots);
        double time = sightings.isEmpty() ? now : sightings.get(0).time;
        for (Spot s = next(spots, time); s != null; s = next(spots, time)) {
            Other o = s.its;
            double dt = Math.max(0, time - o.seen);
            o.goesOn(dt);
            o.isAt(s, dt);
            isSeen(o, time);
        }
        for (Spot s : spots) {
            if (s.its != null || isPart(s, spots) || isKnown(s)) continue;
            // If nobody sees how far away it is, it may be anywhere between there and this robot.
            double touches = TOUCHING - (s.fromX - s.me.x) * s.ux - (s.fromY - s.me.y) * s.uy;
            double away = Math.max(touches, s.away), most = away - touches, middle = s.orNearer ? away - most / 2 : away;
            Other o = new Other();
            o.starts(s.fromX + middle * s.ux, s.fromY + middle * s.uy, s.orNearer ? OFF + most / 4 : s.off);
            o.first = time;
            o.stoodSince = time - SEEMS_TO_STAND;
            others.add(o);
            isSeen(o, time);
            s.its = o;
        }
        looksForMore(spots, time);
        for (int i = others.size() - 1; i >= 0; i--) if (isTwice(others.get(i))) others.remove(i);
        // Whatever should have been in the picture and was not has left.
        Pose me = at(now);
        for (int i = others.size() - 1; i >= 0; i--) {
            Other o = others.get(i);
            if (o.bump || now - o.seen < GONE || isHidden(o, spots)) continue;
            double dx = o.x - me.x, dy = o.y - me.y, c = Math.cos(me.heading), n = Math.sin(me.heading);
            if (wouldSee(from, dx * c + dy * n, -dx * n + dy * c) && !looksLikeWall(me, o.x, o.y)) others.remove(i);
        }
    }

    /** Several robots side by side look like one wide thing. So one that hasn't been found in this picture may still be a part of something in it. */
    private void looksForMore(List<Spot> spots, double time) {
        for (int i = 0; i < others.size(); i++) {
            Other o = others.get(i);
            if (o.bump || isOn(o, spots) || !isIn(o, spots)) continue;
            o.goesOn(Math.max(0, time - o.seen));
            o.decides(0);
            isSeen(o, time);
        }
    }

    /** Whether a few inches of anything in the picture belong to a robot. */
    private boolean isIn(Other o, List<Spot> spots) {
        for (Spot s : spots) {
            int first = -1;
            for (int i = 0; i < s.side.places(); i++) {
                if (s.side.isNearer(i) || nearest(s.x(i), s.y(i)) != o) continue;
                if (first < 0) first = i;
                if (Math.hypot(s.x(i) - s.x(first), s.y(i) - s.y(first)) > LITTLE) return true;
            }
        }
        return false;
    }

    /** The robot that a place in the picture belongs to: the nearest one, or null if none of them is so near. */
    private Other nearest(double itsX, double itsY) {
        Other best = null;
        double least = ITS * ITS;
        for (int i = 0; i < others.size(); i++) {
            Other o = others.get(i);
            double dx = o.x - itsX, dy = o.y - itsY;
            if (dx * dx + dy * dy >= least) continue;
            least = dx * dx + dy * dy;
            best = o;
        }
        return best;
    }

    private static void isSeen(Other o, double time) {
        o.seen = time;
        o.times++;
        o.bump = false;
        if (!o.still()) o.stoodSince = time;
    }

    /** Of all spots and robots that don't belong together yet, the two that fit best, or null. No robot is at two places in one picture. */
    private Spot next(List<Spot> spots, double time) {
        Spot best = null;
        Other its = null;
        double least = NEAR;
        for (Spot s : spots) {
            if (s.its != null) continue;
            for (Other o : others) {
                double d = isOn(o, spots) ? least : s.from(o, time);
                if (d >= least) continue;
                least = d;
                best = s;
                its = o;
            }
        }
        if (best != null) best.its = its;
        return best;
    }

    private static boolean isOn(Other o, List<Spot> spots) {
        for (Spot s : spots) if (s.its == o) return true;
        return false;
    }

    /** Whether this is only another part of a robot that is in the picture already, such as its other wheels. */
    private static boolean isPart(Spot s, List<Spot> spots) {
        for (Spot t : spots) if (t.its != null && Math.hypot(s.x - t.x, s.y - t.y) < PARTS) return true;
        return false;
    }

    /**
     * Whether this shows no end of anything, and at least half of it belongs to robots that are known already. That may be the side of one, far
     * behind its near corner.
     */
    private boolean isKnown(Spot s) {
        if (s.covers == 0) return false;
        int theirs = 0;
        for (int i = 0; i < s.side.places(); i++) if (nearest(s.x(i), s.y(i)) != null) theirs++;
        return 2 * theirs >= s.side.places();
    }

    /** Whether this is the same robot as another one that has been seen more often, because there isn't room for both. */
    private boolean isTwice(Other o) {
        for (Other p : others) if (p != o && p.times >= o.times && Math.hypot(o.x - p.x, o.y - p.y) < PARTS) return true;
        return false;
    }

    private static boolean isHidden(Other o, List<Spot> spots) {
        for (Spot s : spots) if (s.its != o && s.hides(o.x, o.y)) return true;
        return false;
    }

    /** Whether the camera would see a robot there. It does if it sees the floor there, or the floor further away, because the robot hides that. */
    static boolean wouldSee(RobotWatcher camera, double ahead, double left) {
        for (double further = 1; further < 4; further *= 1.2) if (camera.canSee(further * ahead, further * left)) return true;
        return false;
    }

    /** The robot ran into something it did not see. Remembers a robot at this place for a while. */
    public synchronized void bumped(double x, double y) {
        if (isField(x, y)) return;
        Other o = closest(x, y, now);
        if (o == null) {
            o = new Other();
            others.add(o);
            o.first = now;
            o.stoodSince = now - SEEMS_TO_STAND;
        }
        o.starts(x, y, RADIUS / 2);
        o.seen = now;
        o.bump = true;
    }

    /** Somebody that the robot has run into and still touches, or null. */
    public synchronized Other touches(Pose here, double length, double width) {
        for (Other o : others) if (o.bump && Obstacle.circle("robot", o.x, o.y, o.radius()).clearance(here, length, width) < TOUCHES) return o;
        return null;
    }

    /** Forgets robots that were last seen longer ago than this. */
    public synchronized void forget(double seconds) {
        for (int i = others.size() - 1; i >= 0; i--) if (now - others.get(i).seen > seconds) others.remove(i);
    }

    private boolean isField(double x, double y) {
        if (Math.max(Math.abs(x), Math.abs(y)) > wall - AT_WALL) return true;
        for (Obstacle o : known) if (o.distanceTo(x, y) < AT_WALL) return true;
        return false;
    }

    private Other closest(double x, double y, double time) {
        Other best = null;
        double least = NEAR;
        for (Other o : others) {
            double dt = Math.max(0, Math.min(1, time - o.seen));
            double d = Math.hypot(o.x + o.vx * dt - x, o.y + o.vy * dt - y);
            if (d < least) {
                least = d;
                best = o;
            }
        }
        return best;
    }

    /** Robots that are surely there. */
    public synchronized List<Other> others() {
        List<Other> sure = new ArrayList<>();
        for (Other o : others) if (o.sure()) sure.add(o);
        return sure;
    }

    /** Where the others will be so many seconds from now, as things to stay away from. */
    public Obstacle[] soon(double seconds) {
        return soon(seconds, RADIUS);
    }

    /** The same, with your own idea of half their size. */
    public synchronized Obstacle[] soon(double seconds, double radius) {
        List<Obstacle> out = new ArrayList<>();
        for (Other o : others) {
            if (!o.sure()) continue;
            Vec2 p = predict(o, now, seconds);
            out.add(Obstacle.circle("robot", p.x, p.y, radius));
        }
        return out.toArray(new Obstacle[0]);
    }

    /** Nobody drives straight on for long, so this looks ahead less and less eagerly. */
    static Vec2 predict(Other o, double now, double ahead) {
        return new Vec2(o.xIn(now, ahead), o.yIn(now, ahead));
    }
}
