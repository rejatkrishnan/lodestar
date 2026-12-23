package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import java.util.ArrayList;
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

    /** One other robot. */
    public static final class Other {
        public double x, y, vx, vy;
        double seen, first;
        int times;
        boolean bump;

        /** Slower than this is only the camera being unsure. */
        boolean still() {
            return Math.hypot(vx, vy) < 10;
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

    /** @param known things that never move, which are not robots */
    public Traffic(List<Obstacle> known, double wall) {
        this.known = known;
        this.wall = wall;
    }

    /** Remembers where this robot is, because pictures arrive late. Call it on every loop. */
    public void here(double time, Pose pose) {
        double[] p = past[written++ % past.length];
        p[0] = time;
        p[1] = pose.x;
        p[2] = pose.y;
        p[3] = pose.heading;
        for (int i = others.size() - 1; i >= 0; i--) {
            Other o = others.get(i);
            if (time - o.seen > o.lasts()) others.remove(i);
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
    public boolean isField(double time, double ahead, double left) {
        Pose me = at(time);
        double c = Math.cos(me.heading), n = Math.sin(me.heading);
        return isField(me.x + ahead * c - left * n, me.y + ahead * n + left * c);
    }

    /** Takes in one picture. */
    public void see(List<RobotSighting> sightings, RobotWatcher from, double now) {
        List<Other> matched = new ArrayList<>();
        for (RobotSighting s : sightings) {
            Pose me = at(s.time);
            double c = Math.cos(me.heading), n = Math.sin(me.heading);
            // The camera sees the near side. The middle is further away.
            double range = Math.max(1, Math.hypot(s.ahead, s.left)), deeper = (range + RADIUS * 0.85) / range;
            double nearX = me.x + s.ahead * c - s.left * n, nearY = me.y + s.ahead * n + s.left * c;
            double x = me.x + (nearX - me.x) * deeper, y = me.y + (nearY - me.y) * deeper;
            if (isField(nearX, nearY)) continue;
            Other o = closest(x, y, s.time);
            if (o == null) {
                o = new Other();
                o.x = x;
                o.y = y;
                o.first = o.seen = s.time;
                others.add(o);
            } else {
                double dt = Math.max(0, s.time - o.seen);
                double px = o.x + o.vx * dt, py = o.y + o.vy * dt;
                if (dt > 0.005) {
                    double gain = 0.15; // pictures are a little off each time, so believe in speed slowly
                    o.vx += gain * (x - px) / Math.max(dt, 0.04);
                    o.vy += gain * (y - py) / Math.max(dt, 0.04);
                    double v = Math.hypot(o.vx, o.vy);
                    if (v > 80) {
                        o.vx *= 80 / v;
                        o.vy *= 80 / v;
                    }
                }
                o.x = px + 0.55 * (x - px);
                o.y = py + 0.55 * (y - py);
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
            if (from.canSee(dx * c + dy * n, -dx * n + dy * c) && now - o.seen > 0.35) others.remove(i);
        }
    }

    /** The robot ran into something it did not see. Remembers a robot at this place for a while. */
    public void bumped(double x, double y, double now) {
        if (isField(x, y)) return;
        Other o = closest(x, y, now);
        if (o == null) {
            o = new Other();
            others.add(o);
            o.first = now;
        }
        o.x = x;
        o.y = y;
        o.vx = o.vy = 0;
        o.seen = now;
        o.bump = true;
    }

    /** Forgets robots that were last seen longer ago than this. */
    public void forget(double now, double seconds) {
        for (int i = others.size() - 1; i >= 0; i--) if (now - others.get(i).seen > seconds) others.remove(i);
    }

    private boolean isField(double x, double y) {
        if (Math.max(Math.abs(x), Math.abs(y)) > wall - 4) return true;
        for (Obstacle o : known) if (o.distanceTo(x, y) < 4) return true;
        return false;
    }

    private Other closest(double x, double y, double time) {
        Other best = null;
        double least = 16;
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
    public List<Other> others() {
        List<Other> sure = new ArrayList<>();
        for (Other o : others) if (o.sure()) sure.add(o);
        return sure;
    }

    /** Where the others will be {@code ahead} seconds from now, as things to stay away from. */
    public List<Obstacle> soon(double now, double ahead) {
        return soon(now, ahead, RADIUS);
    }

    /** The same, with your own idea of how big they are. */
    public List<Obstacle> soon(double now, double ahead, double radius) {
        List<Obstacle> out = new ArrayList<>();
        for (Other o : others) {
            if (!o.sure()) continue;
            Vec2 p = predict(o, now, ahead);
            out.add(Obstacle.circle("robot", p.x, p.y, radius));
        }
        return out;
    }

    /** Nobody drives straight on for long, so this looks ahead less and less eagerly. */
    static Vec2 predict(Other o, double now, double ahead) {
        if (o.still()) return new Vec2(o.x, o.y);
        double t = Math.min(0.3, Math.max(0, now - o.seen)) + 0.7 * (1 - Math.exp(-ahead / 0.7));
        return new Vec2(o.x + o.vx * t, o.y + o.vy * t);
    }
}
