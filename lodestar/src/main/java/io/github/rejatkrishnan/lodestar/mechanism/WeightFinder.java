package io.github.rejatkrishnan.lodestar.mechanism;

/**
 * Finds out how heavy a mechanism is while it moves: how many volts it takes to make it faster. It compares how hard the mechanism was
 * pushed with how its speed changed, both smoothed in the same way.
 *
 * <p>Not all of the push goes into that. A motor that turns makes volts by itself, and the faster it turns, the more of the push they take. How
 * many they are for each unit per second also says how fast the motor could move it at most. Another part holds a load or overcomes friction,
 * and that stays about the same while the mechanism speeds up and slows down.
 *
 * <p>So this looks for three numbers at once: push = weight · change of speed + slow · speed - load. It is a Kalman filter for the three.
 */
final class WeightFinder {
    private static final double SMOOTH = 0.04; // seconds
    private static final double WRONG = 0.5; // volts by which a push usually is
    private static final double GUESSED = 0.7, GUESSED_SLOW = 0.1; // the shares by which the first guesses may be wrong
    private static final double LOAD_CHANGES = 1, WEIGHT_CHANGES = 0.1, SLOW_CHANGES = 0.05; // in a second, in volts and as shares of these guesses
    private static final double SURPRISE = 2.5; // times more than usual, so something has hit it
    private static final double OBSTACLE = 4; // volts, more than any load it could forget to tell
    private static final double CALMS_DOWN = 0.2; // seconds
    private static final double NOTICED = 0.15; // seconds after which it has been noticed for sure that something holds it

    private double guess, guessedSlow;
    private double weight, load, slow; // the last one is the volts that the motor makes by itself for each unit per second
    private double unsureWeight, both, unsureLoad; // how much they vary, and vary together
    private double unsureSlow, slowWeight, slowLoad;

    private final MotionFit moves = new MotionFit(SMOOTH), pushed = new MotionFit(SMOOTH), spun = new MotionFit(SMOOTH);
    private double pushedTo, pushedSpeed; // of something that weighs one, and only feels the push
    private double spunTo, spunSpeed; // the same for the speed in place of the push
    private double at, learnsFrom;
    private double before, longBefore, beforeAt; // the weight as it was believed to be a moment ago
    private double slowBefore, slowLongBefore;

    /**
     * @param firstGuess the volts for one unit per second more in each second. It may be wrong by a factor of three
     * @param firstSlow the volts for one unit per second, as the type of the motor says
     */
    WeightFinder(double firstGuess, double firstSlow) {
        isAbout(firstGuess, GUESSED, firstSlow, GUESSED_SLOW);
    }

    /** Somebody knows better how heavy it is, and how many volts the motor makes. Both may still be wrong by these shares. */
    void isAbout(double newWeight, double weightOffBy, double newSlow, double slowOffBy) {
        guess = weight = before = longBefore = newWeight;
        unsureWeight = weightOffBy * weightOffBy * weight * weight;
        guessedSlow = slow = slowBefore = slowLongBefore = newSlow;
        unsureSlow = slowOffBy * slowOffBy * slow * slow;
        slowWeight = 0;
        forgetLoad();
    }

    /** It is standing still here. What is known about its weight stays. */
    void begin(double time, double position) {
        at = learnsFrom = beforeAt = time;
        pushedTo = pushedSpeed = spunTo = spunSpeed = 0;
        moves.begin(position, time);
        pushed.begin(0, time);
        spun.begin(0, time);
        forgetLoad();
    }

    /** Something holds it or has just let go of it. What it seemed to learn since that began was wrong. */
    void isHeld() {
        weight = before = longBefore;
        slow = slowBefore = slowLongBefore;
        disturbed();
    }

    /** A moment without lessons, because all that happens now looks like weight. */
    private void disturbed() {
        learnsFrom = at + CALMS_DOWN;
    }

    private void forgetLoad() {
        load = weight * moves.faster + slow * spun.faster - pushed.faster;
        unsureLoad = 4;
        both = slowLoad = 0;
    }

    /**
     * It was pushed this hard for so many seconds.
     *
     * @param volts without those for gravity and friction, as far as they are known
     * @param speed how fast it moved, as far as that has taken volts from the motor
     */
    void push(double volts, double speed, double seconds) {
        pushedTo += (pushedSpeed + volts * seconds / 2) * seconds;
        pushedSpeed += volts * seconds;
        spunTo += (spunSpeed + speed * seconds / 2) * seconds;
        spunSpeed += speed * seconds;
    }

    /** The encoder said that it was here. */
    void isAt(double position, double time) {
        double dt = time - at;
        if (dt <= 0) return;
        at = time;
        moves.isAt(position, time, Double.MAX_VALUE);
        pushed.isAt(pushedTo, time, Double.MAX_VALUE);
        spun.isAt(spunTo, time, Double.MAX_VALUE);
        double faster = moves.faster, spins = spun.faster, missed = pushed.faster - weight * faster + load - slow * spins;
        unsureWeight += WEIGHT_CHANGES * WEIGHT_CHANGES * guess * guess * dt;
        unsureLoad += LOAD_CHANGES * LOAD_CHANGES * dt;
        unsureSlow += SLOW_CHANGES * SLOW_CHANGES * guessedSlow * guessedSlow * dt;
        double toWeight = faster * unsureWeight - both + spins * slowWeight, toLoad = faster * both - unsureLoad + spins * slowLoad;
        double toSlow = faster * slowWeight - slowLoad + spins * unsureSlow;
        double usual = faster * toWeight - toLoad + spins * toSlow
                + WRONG * WRONG * Math.max(1, 2 * SMOOTH / dt); // smoothed readings that follow each other are wrong in the same way
        if (missed * missed > SURPRISE * SURPRISE * usual) disturbed();
        if (time < learnsFrom || Math.abs(load) > OBSTACLE) {
            forgetLoad();
            return;
        }
        if (time - beforeAt > NOTICED) {
            longBefore = before;
            before = weight;
            slowLongBefore = slowBefore;
            slowBefore = slow;
            beforeAt = time;
        }
        weight = Math.max(guess / 4, Math.min(4 * guess, weight + toWeight / usual * missed));
        load += toLoad / usual * missed;
        slow = Math.max(guessedSlow / 3, Math.min(3 * guessedSlow, slow + toSlow / usual * missed));
        unsureWeight -= toWeight * toWeight / usual;
        both -= toWeight * toLoad / usual;
        unsureLoad -= toLoad * toLoad / usual;
        unsureSlow -= toSlow * toSlow / usual;
        slowWeight -= toSlow * toWeight / usual;
        slowLoad -= toSlow * toLoad / usual;
    }

    /** Volts for one unit per second more in each second. */
    double weight() {
        return weight;
    }

    /** Volts for one unit per second. With all volts of the battery it gets as fast as it can. */
    double slow() {
        return slow;
    }

    /** The share by which it may still be wrong. */
    double isOffBy() {
        return Math.max(0.1, Math.min(0.7, Math.sqrt(unsureWeight) / weight));
    }
}
