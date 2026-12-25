package io.github.rejatkrishnan.lodestar.mechanism;

/**
 * Finds out how heavy a mechanism is while it moves: how many volts it takes to make it faster. It compares how hard the mechanism was
 * pushed with how its speed changed, both smoothed in the same way.
 *
 * <p>A part of the push has nothing to do with the weight, because it holds a load or overcomes friction. That part stays about the same
 * while the mechanism speeds up and slows down. So this looks for two numbers at once: push = weight · change of speed + load. It is a Kalman
 * filter for the two.
 */
final class WeightFinder {
    private static final double SMOOTH = 0.04; // seconds
    private static final double WRONG = 0.5; // volts by which a push usually is
    private static final double LOAD_CHANGES = 1, WEIGHT_CHANGES = 0.1; // in a second, in volts and as a share of the first guess
    private static final double SURPRISE = 2.5; // times more than usual, so something has hit it
    private static final double OBSTACLE = 4; // volts, more than any load it could forget to tell
    private static final double CALMS_DOWN = 0.2; // seconds
    private static final double NOTICED = 0.15; // seconds after which it has been noticed for sure that something holds it

    private final double guess;
    private double weight, load;
    private double unsureWeight, both, unsureLoad; // how much they vary, and vary together

    private final MotionFit moves = new MotionFit(SMOOTH), pushed = new MotionFit(SMOOTH);
    private double pushedTo, pushedSpeed; // of something that weighs one, and only feels the push
    private double at, learnsFrom;
    private double before, longBefore, beforeAt; // the weight as it was believed to be a moment ago

    /** @param firstGuess the volts for one unit per second more in each second. It may be wrong by a factor of three. */
    WeightFinder(double firstGuess) {
        guess = weight = before = longBefore = firstGuess;
        unsureWeight = 0.5 * guess * guess;
    }

    /** It is standing still here. What is known about its weight stays. */
    void begin(double time, double position) {
        at = learnsFrom = beforeAt = time;
        pushedTo = pushedSpeed = 0;
        moves.begin(position, time);
        pushed.begin(0, time);
        forgetLoad();
    }

    /** Something holds it or has just let go of it. What seemed to be weight since that began was none. */
    void isHeld() {
        weight = before = longBefore;
        disturbed();
    }

    /** A moment without lessons, because all that happens now looks like weight. */
    private void disturbed() {
        learnsFrom = at + CALMS_DOWN;
    }

    private void forgetLoad() {
        load = weight * moves.faster - pushed.faster;
        unsureLoad = 4;
        both = 0;
    }

    /** It was pushed this hard for so many seconds. Gravity and friction, as far as they are known, are not part of these volts. */
    void push(double volts, double seconds) {
        pushedTo += (pushedSpeed + volts * seconds / 2) * seconds;
        pushedSpeed += volts * seconds;
    }

    /** The encoder said that it was here. */
    void isAt(double position, double time) {
        double dt = time - at;
        if (dt <= 0) return;
        at = time;
        moves.isAt(position, time, Double.MAX_VALUE);
        pushed.isAt(pushedTo, time, Double.MAX_VALUE);
        double faster = moves.faster, missed = pushed.faster - weight * faster + load;
        unsureWeight += WEIGHT_CHANGES * WEIGHT_CHANGES * guess * guess * dt;
        unsureLoad += LOAD_CHANGES * LOAD_CHANGES * dt;
        double usual = faster * faster * unsureWeight - 2 * faster * both + unsureLoad
                + WRONG * WRONG * Math.max(1, 2 * SMOOTH / dt); // smoothed readings that follow each other are wrong in the same way
        if (missed * missed > SURPRISE * SURPRISE * usual) disturbed();
        if (time < learnsFrom || Math.abs(load) > OBSTACLE) {
            forgetLoad();
            return;
        }
        if (time - beforeAt > NOTICED) {
            longBefore = before;
            before = weight;
            beforeAt = time;
        }
        double toWeight = faster * unsureWeight - both, toLoad = faster * both - unsureLoad;
        weight = Math.max(guess / 4, Math.min(4 * guess, weight + toWeight / usual * missed));
        load += toLoad / usual * missed;
        unsureWeight -= toWeight * toWeight / usual;
        both -= toWeight * toLoad / usual;
        unsureLoad -= toLoad * toLoad / usual;
    }

    /** Volts for one unit per second more in each second. */
    double weight() {
        return weight;
    }

    /** The share by which it may still be wrong. */
    double isOffBy() {
        return Math.max(0.1, Math.min(0.7, Math.sqrt(unsureWeight) / weight));
    }
}
