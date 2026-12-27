package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import java.util.ArrayList;
import java.util.Arrays;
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

    private static final double FORGET = 2, FORGET_STILL = 7, FORGET_BUMP = 6;

    /** What is seen within so many inches of a robot is that robot. */
    private static final double NEAR = 16;

    /**
     * How far off a sighting is: so many inches, and so much more for the square of the distance, because then a pixel is more of the floor.
     * And to the side by this share of the distance.
     */
    private static final double OFF = 0.5, FURTHER_OFF = 0.0008, TO_THE_SIDE = 0.02;

    /** When a part of it is outside of the picture, nobody knows how much, so its middle may be so many inches further to the side. */
    private static final double CUT_OFF = 3;

    /** The middles of two robots are never closer than so many inches. */
    private static final double TOUCHING = 14;

    /** While nobody can tell how far away it is, it is less and less likely that it still comes closer, or goes away. In so many seconds. */
    private static final double STOPS = 0.3;

    /** One other robot, in inches on the field and inches per second. */
    public static final class Other {
        /** Nobody knows how fast it is when it is seen first. Most are slower than this. */
        private static final double MAY_MOVE = 25;

        /** How much its speed changes: by so many in/s within a second, by chance. Within a shorter time it is less, by the square root of that. */
        private static final double CHANGES = 45;

        /** Slower than this is only the camera being unsure. So is a speed that is no more than so many times what the filter may be off. */
        private static final double SLOW = 10, UNSURE = 1.5;

        /** Faster than this, no robot goes. */
        private static final double FASTEST = 80;

        public double x, y, vx, vy;
        double seen, first, age;
        int times;
        boolean bump;

        /** How sure all of that is: the covariance of x, y, vx and vy. */
        private final double[][] unsure = new double[4][4];

        /** It is at a place, give or take so many inches, and may move. */
        void starts(double atX, double atY, double off) {
            x = atX;
            y = atY;
            vx = vy = 0;
            for (double[] row : unsure) Arrays.fill(row, 0);
            unsure[0][0] = unsure[1][1] = off * off;
            unsure[2][2] = unsure[3][3] = MAY_MOVE * MAY_MOVE;
        }

        /** So many seconds pass. */
        void goesOn(double dt) {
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

        /** Somebody sees it so many inches further in a direction than it was thought to be, and may be off by {@code off} inches. */
        void isFurther(double ux, double uy, double inches, double off) {
            double[] share = new double[4];
            for (int i = 0; i < 4; i++) share[i] = unsure[i][0] * ux + unsure[i][1] * uy;
            double all = share[0] * ux + share[1] * uy + off * off;
            x += share[0] / all * inches;
            y += share[1] / all * inches;
            vx += share[2] / all * inches;
            vy += share[3] / all * inches;
            for (int i = 0; i < 4; i++) for (int k = 0; k < 4; k++) unsure[i][k] -= share[i] * share[k] / all;
            double fast = Math.hypot(vx, vy);
            if (fast <= FASTEST) return;
            vx *= FASTEST / fast;
            vy *= FASTEST / fast;
        }

        /** In this direction, only so much of its speed is left. */
        void slowsDown(double ux, double uy, double share) {
            double less = (1 - share) * (vx * ux + vy * uy);
            vx -= less * ux;
            vy -= less * uy;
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
            double slow = Math.max(SLOW * SLOW, UNSURE * UNSURE * (unsure[2][2] + unsure[3][3]) / 2);
            return vx * vx + vy * vy < slow;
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

        /** Seconds to remember it without seeing it. One that stands still is likely to be there later. */
        double lasts() {
            if (bump) return FORGET_BUMP;
            if (!sure()) return 0.4;
            return still() ? FORGET_STILL : FORGET;
        }

        /** True once it has been seen often enough to be believed. One picture can be wrong. */
        public boolean sure() {
            return bump || times >= 3;
        }
    }

    private final List<Other> others = new ArrayList<>();
    private final List<Obstacle> known;
    private final double wall;
    private final double[][] past = new double[64][4];
    private int written;
    private double now;
    private final List<RobotSighting> sightings = new ArrayList<>();
    private final RobotWatcher.Field field = this::isField;

    /** @param known things that never move, which are not robots */
    public Traffic(List<Obstacle> known, double wall) {
        this.known = known;
        this.wall = wall;
    }

    /** Takes in what is new, and where this robot is. The robot calls this in every loop. */
    public synchronized void look(List<RobotWatcher> watchers, double time, Pose pose) {
        here(time, pose);
        for (int i = 0; i < watchers.size(); i++) {
            sightings.clear();
            if (watchers.get(i).collect(sightings, field)) see(sightings, watchers.get(i), time);
        }
    }

    /** Remembers where this robot is, because pictures arrive late. */
    synchronized void here(double time, Pose pose) {
        now = time;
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

    private Pose at(double time) {
        double[] best = null;
        for (int i = 0; i < Math.min(written, past.length); i++) {
            if (best == null || Math.abs(past[i][0] - time) < Math.abs(best[0] - time)) best = past[i];
        }
        return best == null ? Pose.ZERO : new Pose(best[1], best[2], best[3]);
    }

    /** Is a spot that was seen at some time part of the field? See {@link RobotWatcher.Field}. */
    boolean isField(double time, double ahead, double left) {
        Pose me = at(time);
        double c = Math.cos(me.heading), n = Math.sin(me.heading);
        return isField(me.x + ahead * c - left * n, me.y + ahead * n + left * c);
    }

    /** Takes in one picture. */
    synchronized void see(List<RobotSighting> sightings, RobotWatcher from, double now) {
        List<Other> matched = new ArrayList<>();
        for (RobotSighting s : sightings) {
            Pose me = at(s.time);
            double c = Math.cos(me.heading), n = Math.sin(me.heading);
            // The camera sees the near side, and sometimes not all of that. The middle is further away.
            double range = Math.max(1, Math.hypot(s.ahead, s.left)), deeper = (range + RADIUS * 0.85) / range;
            boolean cut = s.onLeft != s.onRight;
            double more = cut ? Math.max(0, RADIUS * 0.85 - s.width / 2) * (s.onLeft ? 1 : -1) / range : 0;
            double ahead = s.ahead - more * s.left, left = s.left + more * s.ahead;
            double nearX = me.x + ahead * c - left * n, nearY = me.y + ahead * n + left * c;
            double x = me.x + (nearX - me.x) * deeper, y = me.y + (nearY - me.y) * deeper;
            if (isField(nearX, nearY)) continue;
            Other o = s.orNearer ? closestOn(me, x, y, s.time) : closest(x, y, s.time);
            if (s.orNearer) {
                // Its direction is right. How far away it is, the robot knows from before, or takes it to be about half as far.
                double share = o == null ? (range / 2 + RADIUS * 0.85) / (range * deeper) : share(me, x, y, o, s.time);
                share = Math.max(share, TOUCHING / (range * deeper));
                x = me.x + (x - me.x) * share;
                y = me.y + (y - me.y) * share;
            }
            double off = s.orNearer ? range / 3 : OFF + FURTHER_OFF * range * range, aside = (cut ? CUT_OFF : OFF) + TO_THE_SIDE * range;
            if (o == null) {
                o = new Other();
                o.starts(x, y, off);
                o.first = o.seen = s.time;
                others.add(o);
            } else {
                double dt = Math.max(0, s.time - o.seen);
                o.goesOn(dt);
                double ux = (nearX - me.x) / range, uy = (nearY - me.y) / range, dx = x - o.x, dy = y - o.y;
                o.isFurther(ux, uy, dx * ux + dy * uy, off);
                dx = x - o.x;
                dy = y - o.y;
                o.isFurther(-uy, ux, dy * ux - dx * uy, aside);
                if (s.orNearer) o.slowsDown(ux, uy, Math.exp(-dt / STOPS));
                double away = Math.hypot(o.x - me.x, o.y - me.y);
                if (away < TOUCHING) {
                    o.x = me.x + TOUCHING * ux;
                    o.y = me.y + TOUCHING * uy;
                }
                o.seen = s.time;
                o.bump = false;
            }
            o.times++;
            matched.add(o);
        }
        // Whatever should have been in the picture and was not has left.
        Pose me = at(now);
        for (int i = others.size() - 1; i >= 0; i--) {
            Other o = others.get(i);
            if (matched.contains(o) || o.bump) continue;
            double dx = o.x - me.x, dy = o.y - me.y, c = Math.cos(me.heading), n = Math.sin(me.heading);
            if (now - o.seen > 0.35 && wouldSee(from, dx * c + dy * n, -dx * n + dy * c)) others.remove(i);
        }
    }

    /** Whether the camera would see a robot there. It does if it sees the floor there, or the floor further away, because the robot hides that. */
    private static boolean wouldSee(RobotWatcher camera, double ahead, double left) {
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
        if (Math.max(Math.abs(x), Math.abs(y)) > wall - 4) return true;
        for (Obstacle o : known) if (o.distanceTo(x, y) < 4) return true;
        return false;
    }

    /** The robot that is closest to the way from one place to another, or null. */
    private Other closestOn(Pose me, double x, double y, double time) {
        Other best = null;
        double least = NEAR;
        for (Other o : others) {
            double share = share(me, x, y, o, time), dt = Math.max(0, Math.min(1, time - o.seen));
            double d = Math.hypot(o.x + o.vx * dt - me.x - (x - me.x) * share, o.y + o.vy * dt - me.y - (y - me.y) * share);
            if (d < least) {
                least = d;
                best = o;
            }
        }
        return best;
    }

    /** What share of the way from one place to another it is to where the other robot is closest. */
    private static double share(Pose me, double x, double y, Other o, double time) {
        double dt = Math.max(0, Math.min(1, time - o.seen)), dx = x - me.x, dy = y - me.y;
        double along = ((o.x + o.vx * dt - me.x) * dx + (o.y + o.vy * dt - me.y) * dy) / Math.max(1, dx * dx + dy * dy);
        return Math.max(0, Math.min(1, along));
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
