package io.github.rejatkrishnan.lodestar.mechanism;

/**
 * Finds out how something moves from the places where it was seen. A turret that knows this of its goal moves along with it, instead of
 * running after it.
 */
final class MotionFit {
    private final double forgets;
    private double place, seenAt;

    /** How fast it moves now, per second, and how much faster that gets in each second. */
    double speed, faster;

    /**
     * @param seconds after which a place counts for a third as much. Shorter follows quicker, longer shakes less when the places are not
     *     exact
     */
    MotionFit(double seconds) {
        forgets = seconds;
    }

    /** It is here, and does not move. */
    void begin(double now, double time) {
        place = now;
        speed = faster = 0;
        seenAt = time;
    }

    /**
     * It is here now.
     *
     * @param jump when it is this far from where it would have moved, somebody has put it there
     */
    void isAt(double now, double time, double jump) {
        double dt = time - seenAt;
        if (dt <= 0) return;
        seenAt = time;
        place += (speed + faster * dt / 2) * dt;
        speed += faster * dt;
        double missed = now - place;
        if (Math.abs(missed) > jump) {
            place = now;
            faster = 0;
            return;
        }
        // Fits a place, a speed and its change to all that it has seen, and forgets the old bit by bit.
        double old = Math.exp(-dt / forgets), fresh = 1 - old;
        place += (1 - old * old * old) * missed;
        speed += 1.5 * fresh * fresh * (1 + old) * missed / dt;
        faster += fresh * fresh * fresh * missed / (dt * dt);
    }
}
