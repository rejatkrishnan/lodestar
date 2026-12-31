package io.github.rejatkrishnan.lodestar.plan;

import java.util.Arrays;

/** Where something is and how fast it goes, as far as the pictures tell, and how sure that is. This is a Kalman filter. */
final class Guess {
    /**
     * A look tells nothing new if all like it together would be worse than what is known already: that is less than this share of theirs, squared. A
     * look that is only a little worse still counts. Otherwise the first few would decide, right or wrong.
     */
    private static final double WORSE = 0.5;

    private final boolean stands;
    private final double mayMove, changes, drifts, fastest, slows, same;
    private final double[][] unsure = new double[4][4]; // the covariance of x, y, vx and vy
    double x, y, vx, vy;

    private Guess(boolean stands, double mayMove, double changes, double drifts, double fastest, double slows, double same) {
        this.stands = stands;
        this.mayMove = mayMove;
        this.changes = changes;
        this.drifts = drifts;
        this.fastest = fastest;
        this.slows = slows;
        this.same = same;
    }

    /**
     * For something that never moves.
     *
     * @param drifts it is not always seen at the same place. In a second, that may change by so many inches
     * @param same all pictures from one place are off by the same, up to this share of what one may be off. So this never gets surer than that, no
     *     matter how many there are. And a look from much further away doesn't move what has been seen better before
     */
    static Guess stands(double drifts, double same) {
        return new Guess(true, 0, 0, drifts, 0, 0, same);
    }

    /**
     * For something that moves.
     *
     * @param mayMove nobody knows how fast it is when it is seen first. Most are slower than this
     * @param changes how much its speed changes: by so many in/s within a second, by chance. Within a shorter time it is less, by the square root of
     *     that
     * @param fastest it is never faster than this
     * @param slows if nothing drives it, it loses so much of its speed in each second
     */
    static Guess moves(double mayMove, double changes, double fastest, double slows) {
        return new Guess(false, mayMove, changes, 0, fastest, slows, 0);
    }

    /** It is at a place, give or take so many inches. */
    void starts(double atX, double atY, double off) {
        x = atX;
        y = atY;
        vx = vy = 0;
        for (double[] row : unsure) Arrays.fill(row, 0);
        unsure[0][0] = unsure[1][1] = off * off;
        if (!stands) unsure[2][2] = unsure[3][3] = mayMove * mayMove;
    }

    /** It stands where the other guess has it now. */
    void stopsAt(Guess other) {
        x = other.x;
        y = other.y;
        for (int i = 0; i < 2; i++) for (int k = 0; k < 2; k++) unsure[i][k] = other.unsure[i][k];
    }

    /** So many seconds pass. */
    void goesOn(double dt) {
        if (stands) {
            for (int i = 0; i < 2; i++) unsure[i][i] += drifts * drifts * dt;
            return;
        }
        double speed = Math.sqrt(vx * vx + vy * vy), left = slows == 0 ? 1 : Math.max(0, 1 - slows * dt / Math.max(1e-9, speed));
        double rolls = left > 0 ? (1 + left) / 2 * dt : speed / slows / 2; // it may stop before that
        x += vx * rolls;
        y += vy * rolls;
        vx *= left;
        vy *= left;
        for (int i = 0; i < 2; i++) {
            for (int k = 0; k < 4; k++) unsure[i][k] += dt * unsure[i + 2][k];
        }
        for (int i = 0; i < 2; i++) {
            for (int k = 0; k < 4; k++) unsure[k][i] += dt * unsure[k][i + 2];
            unsure[i + 2][i + 2] += changes * changes * dt;
        }
    }

    /**
     * Somebody sees it so many inches further in a direction than it was thought to be, and may be off by {@code off} inches. Returns how likely that
     * was, as a logarithm.
     */
    double isFurther(double ux, double uy, double inches, double off) {
        double was = unsure(ux, uy), all = was + off * off, least = same * same * off * off;
        double likely = -(inches * inches / all + Math.log(all)) / 2;
        if (was < WORSE * least) return likely;
        double[] share = new double[4];
        for (int i = 0; i < 4; i++) share[i] = unsure[i][0] * ux + unsure[i][1] * uy;
        x += share[0] / all * inches;
        y += share[1] / all * inches;
        vx += share[2] / all * inches;
        vy += share[3] / all * inches;
        for (int i = 0; i < 4; i++) for (int k = 0; k < 4; k++) unsure[i][k] -= share[i] * share[k] / all;
        double more = Math.max(0, Math.min(was, least) - unsure(ux, uy));
        unsure[0][0] += more * ux * ux;
        unsure[0][1] += more * ux * uy;
        unsure[1][0] += more * ux * uy;
        unsure[1][1] += more * uy * uy;
        double fast = Math.hypot(vx, vy);
        if (fast > fastest) {
            vx *= fastest / fast;
            vy *= fastest / fast;
        }
        return likely;
    }

    /** How far off it may be in this direction, squared. */
    double unsure(double ux, double uy) {
        return unsure[0][0] * ux * ux + 2 * unsure[0][1] * ux * uy + unsure[1][1] * uy * uy;
    }

    /** It bounces off walls that are so many inches away from the middle of the field, with this share of its speed. */
    void bounces(double most, double share) {
        if (Math.abs(x) > most) {
            if (x * vx > 0) vx *= -share;
            x = Math.copySign(most, x);
        }
        if (Math.abs(y) > most) {
            if (y * vy > 0) vy *= -share;
            y = Math.copySign(most, y);
        }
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
