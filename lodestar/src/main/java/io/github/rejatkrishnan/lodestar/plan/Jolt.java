package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;

/** Feels when something hits the robot: its speed changes at once then, by more than its own wheels can do in such a short time. */
public final class Jolt {
    /** A hit is over after so many seconds, and after some more it doesn't count any longer. */
    private static final double AT_ONCE = 0.06, COUNTS = 0.3;

    /**
     * A robot that runs into something, or turns one of its corners into it, hardly ever changes its speed by more inches per second than
     * this without being stopped. Somebody else who drives can do that.
     */
    private static final double HARD = 22;

    /** Whoever stands in its way stops it. So its speed ahead changes by at least this share of its speed to the side then. */
    private static final double STOPS = 0.5;

    /** It compares its speed with that in the last so many loops. */
    private static final int KEEPS = 16;

    /** After a hard hit, it remembers for so many seconds where the robot has been since then: each so many seconds, and at most so many places. */
    private static final double REMEMBERS = 2.5, EACH = 0.03;
    private static final int PLACES = 32;

    private final double[] times = new double[KEEPS], ahead = new double[KEEPS], aside = new double[KEEPS];
    private final Twist[] moves = new Twist[KEEPS];
    private final Pose[] poses = new Pose[KEEPS];
    private int next, known;
    private double at = Double.NEGATIVE_INFINITY, changesAhead, changesAside;

    private final Pose[] places = new Pose[PLACES];
    private int count;
    private double each, placedAt, hitAt = Double.NEGATIVE_INFINITY;
    private Pose hit;
    private Twist change = Twist.ZERO;

    /**
     * What the robot measures in every loop.
     *
     * @param speed of its middle, as it sees that itself
     * @param pivot so many inches in front of its middle it turns around
     * @param way 1 if it has to go ahead, and -1 if it has to go back
     */
    public void reads(double now, Pose pose, Twist speed, double pivot, double way) {
        double goesAhead = speed.vx * way, goesAside = speed.vy + pivot * speed.omega;
        if (now - at > COUNTS) changesAhead = changesAside = 0;
        if (now - hitAt > REMEMBERS) count = 0;
        if (known > 0 && now - times[Math.floorMod(next - 1, KEEPS)] > AT_ONCE) known = 0; // it has not looked for a while
        for (int i = 1; i <= known; i++) {
            int k = Math.floorMod(next - i, KEEPS);
            if (now - times[k] > AT_ONCE) break;
            double x = goesAhead - ahead[k], y = goesAside - aside[k];
            if (x * x + y * y <= changesAhead * changesAhead + changesAside * changesAside) continue;
            changesAhead = x;
            changesAside = y;
            at = now;
            if (!isHard()) continue;
            hitAt = now;
            hit = pose;
            change = new Twist(speed.vx - moves[k].vx, speed.vy - moves[k].vy, speed.omega - moves[k].omega);
            places[0] = poses[k];
            count = 1;
            each = EACH;
            placedAt = now;
        }
        if (count > 0 && now - placedAt >= each) {
            if (count == PLACES) { // from now on, every second one is enough
                count /= 2;
                for (int i = 0; i < count; i++) places[i] = places[2 * i];
                each *= 2;
            }
            places[count++] = pose;
            placedAt = now;
        }
        times[next] = now;
        ahead[next] = goesAhead;
        aside[next] = goesAside;
        moves[next] = speed;
        poses[next] = pose;
        next = (next + 1) % KEEPS;
        known = Math.min(KEEPS, known + 1);
    }

    /** Whether something has just hit it that hard. */
    public boolean isHard() {
        return changesAhead * changesAhead + changesAside * changesAside > HARD * HARD;
    }

    /** Whether somebody has just pushed it from behind or from the side. Then nobody has to stand in front of it. */
    public boolean isShove() {
        return isHard() && changesAhead > -STOPS * Math.abs(changesAside);
    }

    /** Whether it remembers a hard hit, and where the robot has been since then. */
    public boolean remembers() {
        return count > 0;
    }

    /** Where the robot was when something hit it. */
    Pose hit() {
        return hit;
    }

    /** How much the hit has changed its speed, as it sees that itself. */
    Twist change() {
        return change;
    }

    /** At so many places it has been from just before the hit until now. */
    int count() {
        return count;
    }

    Pose place(int i) {
        return places[i];
    }
}
