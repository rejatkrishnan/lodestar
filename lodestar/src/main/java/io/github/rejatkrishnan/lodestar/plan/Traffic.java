package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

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

    /** The middles of two robots are never closer than so many inches. */
    private static final double TOUCHING = 14;

    /**
     * When the camera can't see its lower end, it is no further away than where the picture begins, give or take so many inches. It is less and
     * less likely then that it still comes closer, or goes away. In so many seconds.
     */
    private static final double AT_MOST = 2, STOPS = 0.3;

    /** Where a robot is and how fast it goes, as far as the pictures tell, and how sure that is. This is a Kalman filter. */
    private static final class Guess {
        /** Nobody knows how fast it is when it is seen first. Most are slower than this. */
        private static final double MAY_MOVE = 25;

        /** How much its speed changes: by so many in/s within a second, by chance. Within a shorter time it is less, by the square root of that. */
        private static final double CHANGES = 45;

        /** A parked robot is not always seen at the same place. In a second, that may change by so many inches. */
        private static final double DRIFTS = 1;

        private final boolean parked;
        private final double[][] unsure = new double[4][4]; // the covariance of x, y, vx and vy
        double x, y, vx, vy;

        /** @param parked whether it never moves */
        Guess(boolean parked) {
            this.parked = parked;
        }

        /** It is at a place, give or take so many inches. */
        void starts(double atX, double atY, double off) {
            x = atX;
            y = atY;
            vx = vy = 0;
            for (double[] row : unsure) Arrays.fill(row, 0);
            unsure[0][0] = unsure[1][1] = off * off;
            if (!parked) unsure[2][2] = unsure[3][3] = MAY_MOVE * MAY_MOVE;
        }

        /** It stands where the other guess has it now. */
        void stopsAt(Guess other) {
            x = other.x;
            y = other.y;
            for (int i = 0; i < 2; i++) for (int k = 0; k < 2; k++) unsure[i][k] = other.unsure[i][k];
        }

        /** So many seconds pass. */
        void goesOn(double dt) {
            if (parked) {
                for (int i = 0; i < 2; i++) unsure[i][i] += DRIFTS * DRIFTS * dt;
                return;
            }
            x += vx * dt;
            y += vy * dt;
            for (int i = 0; i < 2; i++) {
                for (int k = 0; k < 4; k++) unsure[i][k] += dt * unsure[i + 2][k];
            }
            for (int i = 0; i < 2; i++) {
                for (int k = 0; k < 4; k++) unsure[k][i] += dt * unsure[k][i + 2];
                unsure[i + 2][i + 2] += CHANGES * CHANGES * dt;
            }
        }

        /**
         * Somebody sees it so many inches further in a direction than it was thought to be, and may be off by {@code off} inches. Returns how
         * likely that was, as a logarithm.
         */
        double isFurther(double ux, double uy, double inches, double off) {
            double[] share = new double[4];
            for (int i = 0; i < 4; i++) share[i] = unsure[i][0] * ux + unsure[i][1] * uy;
            double all = share[0] * ux + share[1] * uy + off * off;
            x += share[0] / all * inches;
            y += share[1] / all * inches;
            vx += share[2] / all * inches;
            vy += share[3] / all * inches;
            for (int i = 0; i < 4; i++) for (int k = 0; k < 4; k++) unsure[i][k] -= share[i] * share[k] / all;
            double fast = Math.hypot(vx, vy);
            if (fast > FASTEST) {
                vx *= FASTEST / fast;
                vy *= FASTEST / fast;
            }
            return -(inches * inches / all + Math.log(all)) / 2;
        }

        /** In this direction, only so much of its speed is left. */
        void slowsDown(double ux, double uy, double share) {
            double less = (1 - share) * (vx * ux + vy * uy);
            vx -= less * ux;
            vy -= less * uy;
        }

        /** How many inches it is away from a place, in this direction. */
        double from(double placeX, double placeY, double ux, double uy) {
            return (x - placeX) * ux + (y - placeY) * uy;
        }
    }

    /**
     * One other robot, in inches on the field and inches per second.
     *
     * <p>Either it is parked, or it moves. No picture is exact, so a robot that goes by the last few of them alone would see parked ones wander
     * about. This keeps one guess for each, and goes by the one that fits the pictures better.
     */
    public static final class Other {
        /**
         * It moves or is parked once that is so much more likely, as a logarithm. That never counts for more than the second number. And one picture
         * never counts for more than the third one, because it can be wrong.
         */
        private static final double SURELY = 2, AT_MOST = 4, ONE_PICTURE = 2;

        public double x, y, vx, vy;
        double seen, first, age;
        int times;
        boolean bump;
        private final Guess parks = new Guess(true), drives = new Guess(false);
        private double moves; // how much more likely it is that it moves
        private boolean still = true;

        /** It is at a place, give or take so many inches, and may move. */
        void starts(double atX, double atY, double off) {
            parks.starts(atX, atY, off);
            drives.starts(atX, atY, off);
            moves = 0;
            still = true;
            is();
        }

        /** So many seconds pass. */
        void goesOn(double dt) {
            parks.goesOn(dt);
            drives.goesOn(dt);
        }

        /** A camera sees it there. The last time was so many seconds ago. */
        void isAt(Spot s, double dt) {
            double fits = 0;
            for (Guess g : new Guess[] {drives, parks}) {
                double likely = 0, along = g.from(s.fromX, s.fromY, s.ux, s.uy), further = s.away - along;
                if (!s.orNearer) {
                    likely = g.isFurther(s.ux, s.uy, further, s.off);
                } else {
                    if (further < -Traffic.AT_MOST) g.isFurther(s.ux, s.uy, further, Traffic.AT_MOST);
                    g.slowsDown(s.ux, s.uy, Math.exp(-dt / STOPS));
                }
                double left = (s.fromY - g.y) * s.ux - (s.fromX - g.x) * s.uy, over = Math.max(0, Math.abs(left) - s.anywhere(along));
                if (over > 0 || s.covers == 0) likely += g.isFurther(-s.uy, s.ux, Math.copySign(over, left), s.aside);
                fits += g == drives ? likely : -likely;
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

        private void decides(double fits) {
            moves = Math.max(-AT_MOST, Math.min(AT_MOST, moves + Math.max(-ONE_PICTURE, Math.min(ONE_PICTURE, fits))));
            if (Math.abs(moves) > SURELY) still = moves < 0;
            if (moves == AT_MOST) {
                // It isn't where it was thought to be parked. Perhaps it stops just now.
                parks.stopsAt(drives);
                moves = SURELY;
            }
            is();
        }

        private void is() {
            Guess g = still ? parks : drives;
            x = g.x;
            y = g.y;
            vx = g.vx;
            vy = g.vy;
        }

        /** Half its size in inches, as far as anybody can tell. */
        public double radius() {
            return RADIUS;
        }

        /** Seconds since it was seen last. */
        public double age() {
            return age;
        }

        /** Whether it stands, as far as anybody can tell. */
        boolean still() {
            return still;
        }

        /** Whether it has been seen for so long that it is surely parked. */
        boolean isParked() {
            return still && moves < -SURELY;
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
            return isParked() ? FORGET_PARKED : still ? FORGET_STANDING : FORGET_MOVING;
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
            double x = thenX(s.ahead, s.left), y = thenY(s.ahead, s.left);
            return !Traffic.this.mayBeWall(then, x, y) && !isField(then, x, y);
        }

        @Override
        public Pose robotAt(double time) {
            return lost || written == 0 ? null : at(time);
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
        for (Solid s : solids) if (s.leans()) leaning.add(s);
    }

    /** Takes in what is new, and where this robot is. The robot calls this in every loop. */
    public void look(List<RobotWatcher> watchers, double time, Pose pose) {
        look(watchers, time, pose, false);
    }

    /** @param isLost whether nobody has said where this robot is, and no camera has found out */
    public synchronized void look(List<RobotWatcher> watchers, double time, Pose pose, boolean isLost) {
        lost = isLost;
        here(time, pose);
        for (int i = 0; i < watchers.size(); i++) {
            sightings.clear();
            if (!watchers.get(i).collect(sightings, field)) continue;
            floor.picture(watchers.get(i), time);
            see(sightings, watchers.get(i), time);
        }
        floor.look(time, pose);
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
        final double fromX, fromY, lensX, lensY; // where the line to its middle begins, and the camera
        final double x, y, ux, uy, away; // the middle, the direction of that line, and how many inches along it
        double off, aside; // how far off that may be, along the line and beside it
        final double covers; // if it goes on to both sides, so many inches of it are in the picture. Otherwise 0
        final boolean orNearer; // whether it may also be nearer
        Other its;

        Spot(Pose me, RobotSighting s) {
            this.me = me;
            double c = Math.cos(me.heading), n = Math.sin(me.heading);
            NearSide its = s.side;
            fromX = me.x + its.fromAhead * c - its.fromLeft * n;
            fromY = me.y + its.fromAhead * n + its.fromLeft * c;
            lensX = me.x + s.lensAhead * c - s.lensLeft * n;
            lensY = me.y + s.lensAhead * n + s.lensLeft * c;
            x = me.x + its.middleAhead * c - its.middleLeft * n;
            y = me.y + its.middleAhead * n + its.middleLeft * c;
            away = Math.max(1, Math.hypot(x - fromX, y - fromY));
            ux = (x - fromX) / away;
            uy = (y - fromY) / away;
            covers = s.onLeft && s.onRight ? s.width : 0;
            orNearer = its.orNearer;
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
            return Math.min(from(o.parks, 0), from(o.drives, Math.max(0, Math.min(1, time - o.seen))));
        }

        private double from(Guess g, double dt) {
            double dx = g.x + g.vx * dt - fromX, dy = g.y + g.vy * dt - fromY, along = dx * ux + dy * uy;
            // If nobody sees how far away it is, it may be anywhere up to there.
            double beyond = orNearer && along < away ? Math.min(0, along) : along - away;
            return Math.hypot(beyond, Math.max(0, Math.abs(dx * uy - dy * ux) - anywhere(along)));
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
            if (s.its != null || isPart(s, spots)) continue;
            // If nobody sees how far away it is, it may be anywhere between there and this robot.
            double touches = TOUCHING - (s.fromX - s.me.x) * s.ux - (s.fromY - s.me.y) * s.uy;
            double away = Math.max(touches, s.away), most = away - touches, middle = s.orNearer ? away - most / 2 : away;
            Other o = new Other();
            o.starts(s.fromX + middle * s.ux, s.fromY + middle * s.uy, s.orNearer ? OFF + most / 4 : s.off);
            o.first = time;
            others.add(o);
            isSeen(o, time);
            s.its = o;
        }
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

    private static void isSeen(Other o, double time) {
        o.seen = time;
        o.times++;
        o.bump = false;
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
        }
        o.starts(x, y, RADIUS / 2);
        o.seen = now;
        o.bump = true;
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
