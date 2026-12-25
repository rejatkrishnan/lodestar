package io.github.rejatkrishnan.lodestar.mechanism;

/**
 * Finds out how hard gravity pulls a mechanism, and how much friction there is, while it moves. Something heavy takes more volts on its way
 * up, and fewer on its way down. Friction takes the same volts both ways. So one can tell the two apart once it has moved both ways. This is
 * a Kalman filter for the two.
 *
 * <p>As long as the hub works, nobody needs to know that. The motor just has to push harder, whatever the reason is. But when the hub is
 * without power, the mechanism falls or rolls on, and nobody counts how far. How far that is depends on just these two, see
 * {@link UnseenWay}.
 */
final class GravityFinder {
    /** Volts by which a load usually is wrong, and the share that comes on top while the mechanism changes its speed. */
    private static final double WRONG = 0.4, SPEEDS_UP = 0.3;

    /** Seconds for which it is wrong in the same way, and by how many volts both may change in a second. */
    private static final double LASTS = 0.15, CHANGES = 0.3;

    /** The volts that would hold all of its weight, and those that friction takes. */
    double gravity, friction;

    /** How unsure that is: the variances of both, and how much they vary together. */
    double unsureGravity, both, unsureFriction;

    /** Nothing has moved yet. So all there is to go by are these volts, and each of them may be off by about that many. */
    GravityFinder(double gravity, double gravityOff, double friction, double frictionOff) {
        this.gravity = gravity;
        this.friction = friction;
        unsureGravity = gravityOff * gravityOff;
        unsureFriction = frictionOff * frictionOff;
    }

    /**
     * It moves.
     *
     * @param volts that gravity and friction seem to take right now, counted upward
     * @param shape how much of its weight the motor has to hold here, from -1 to 1
     * @param way 1 while it moves up, -1 while it moves down
     * @param faster volts that go into the change of its speed at the moment
     * @param seconds since the last time
     */
    void learn(double volts, double shape, double way, double faster, double seconds) {
        if (seconds <= 0) return;
        unsureGravity += CHANGES * CHANGES * seconds;
        unsureFriction += CHANGES * CHANGES * seconds;
        double toGravity = shape * unsureGravity + way * both, toFriction = shape * both + way * unsureFriction;
        double noise = (WRONG * WRONG + SPEEDS_UP * SPEEDS_UP * faster * faster) * Math.max(1, LASTS / seconds);
        double usual = shape * toGravity + way * toFriction + noise, missed = volts - shape * gravity - way * friction;
        gravity += toGravity / usual * missed;
        friction += toFriction / usual * missed;
        unsureGravity -= toGravity * toGravity / usual;
        both -= toGravity * toFriction / usual;
        unsureFriction -= toFriction * toFriction / usual;
    }
}
