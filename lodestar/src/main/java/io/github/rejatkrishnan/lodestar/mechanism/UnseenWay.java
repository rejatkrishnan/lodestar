package io.github.rejatkrishnan.lodestar.mechanism;

import java.util.function.DoubleUnaryOperator;

/**
 * Works out how far a mechanism has moved while its hub was without power. Nobody has counted that. Its motor has let go of it, so it coasts
 * on, or it falls. Motors that sit on another hub brake it.
 *
 * <p>How far depends on its weight and on its friction, and nobody knows them exactly. So this tries many combinations. It believes those
 * that lead to the speed which the hub reports once it is back. When they end far apart, it says so.
 */
final class UnseenWay {
    /** How far from the most likely amount of friction, gravity and mass it tries, in standard deviations. */
    private static final double[] FRICTION = {-2.4, -1.6, -0.8, 0, 0.8, 1.6, 2.4}, GRAVITY = {-2, -1, 0, 1, 2}, MASS = {-1.2, 0, 1.2};

    /** There is always some friction, in volts. */
    private static final double LEAST = 0.05;

    private static final double STEP = 0.02, LONGEST = 10; // seconds. After that it stands still anyway

    /** A hub reports how far an encoder has turned in the last so many seconds. */
    private static final double LATELY = 0.05;

    /** It is within the doubt of where it seems to be this often. */
    private static final double SURE = 0.93;

    private final MotorModel motor;
    private final DoubleUnaryOperator shape;
    private final GravityFinder pulls;
    private final double low, high;
    private double massOff; // the share by which the mass in the model may be wrong
    private double helpers, volts, pushes; // the share of its motors on other hubs, and with what and for how long they still push it

    private final double[] ends = new double[FRICTION.length * GRAVITY.length * MASS.length], likely = new double[ends.length];

    /** Where it probably is now, and about how far from there it may be. */
    double place, doubt;

    /**
     * @param motor where the mechanism was when its hub was read last, how fast it moved, and how its motor moves it
     * @param shape how much of its weight the motor has to hold at each place, from -1 to 1
     * @param pulls what is known about its weight and its friction
     * @param low its ends, which nothing gets past
     */
    UnseenWay(MotorModel motor, DoubleUnaryOperator shape, GravityFinder pulls, double low, double high) {
        this.motor = motor;
        this.shape = shape;
        this.pulls = pulls;
        this.low = low;
        this.high = high;
    }

    /** The mass in the model may be wrong by about this share. */
    void massIsOffBy(double share) {
        massOff = share;
    }

    /** This share of its motors has power all the time. They go on with these volts for so many seconds, and brake after that. */
    void hasHelpers(double share, double lastVolts, double seconds) {
        helpers = share;
        volts = lastVolts;
        pushes = seconds;
    }

    /**
     * Follows all of the way.
     *
     * @param seconds how long that took
     * @param reported how fast the hub says that it moves now
     * @param tick how far it moves for one tick of the encoder
     */
    void take(double seconds, double reported, double tick) {
        double end = Math.min(seconds, LONGEST), blur = tick / LATELY + 0.1 * Math.abs(reported) + 0.01 * 12 / motor.kV;
        // What is known about gravity and friction is known about both together.
        double gravityOff = Math.sqrt(pulls.unsureGravity), along = gravityOff > 0 ? pulls.both / gravityOff : 0;
        double frictionOff = Math.sqrt(Math.max(0, pulls.unsureFriction - along * along));
        // What is left of its motors has to move all of it.
        double strength = helpers > 0 ? helpers : 1, all = 0;
        int n = 0;
        for (double g : GRAVITY) {
            double pull = pulls.gravity + g * gravityOff;
            for (double f : FRICTION) {
                double rubs = Math.max(LEAST, pulls.friction + g * along + f * frictionOff);
                for (double m : MASS) {
                    MotorModel moves = motor.copy();
                    moves.kS = rubs / strength;
                    moves.kA *= Math.exp(m * massOff) / strength;
                    follow(moves, pull / strength, 0, end - LATELY);
                    double before = moves.position;
                    follow(moves, pull / strength, Math.max(0, end - LATELY), end);
                    double odd = ((moves.position - before) / LATELY - reported) / blur;
                    ends[n] = moves.position;
                    likely[n] = Math.exp(-(g * g + f * f + m * m + odd * odd) / 2) + 1e-6;
                    all += likely[n++];
                }
            }
        }
        judge(all, tick);
    }

    /** Some of the ways may lead to one end, and the others to somewhere else. Then it goes by most of them. */
    private void judge(double all, double tick) {
        double first = Double.MAX_VALUE, last = -Double.MAX_VALUE;
        for (double end : ends) {
            first = Math.min(first, end);
            last = Math.max(last, end);
        }
        double least = first, middle = last;
        for (int i = 0; i < 30; i++) {
            double at = (least + middle) / 2;
            if (between(first, at) < 0.5 * all) least = at;
            else middle = at;
        }
        double near = tick + (last - first) / 5, sum = 0, places = 0;
        for (int i = 0; i < ends.length; i++) {
            double apart = (ends[i] - middle) / near, share = likely[i] * Math.exp(-apart * apart / 2);
            sum += share;
            places += share * ends[i];
        }
        place = sum > 0 ? places / sum : middle;
        double less = 0, off = last - first;
        for (int i = 0; i < 30; i++) {
            double by = (less + off) / 2;
            if (between(place - by, place + by) < SURE * all) less = by;
            else off = by;
        }
        doubt = off + 0.03 * Math.abs(place - motor.position) + tick;
    }

    /** How likely it is that it ends between these two places. */
    private double between(double from, double to) {
        double sum = 0;
        for (int i = 0; i < ends.length; i++) if (ends[i] >= from && ends[i] <= to) sum += likely[i];
        return sum;
    }

    private void follow(MotorModel moves, double pull, double from, double to) {
        for (double t = from; t < to - 1e-9; t += STEP) {
            double step = Math.min(STEP, to - t), holds = pull * shape.applyAsDouble(moves.position), before = moves.position;
            if (helpers > 0) moves.move(t < pushes ? volts : 0, holds, step);
            else moves.roll(holds, step);
            double inside = Math.max(low, Math.min(high, moves.position));
            if (inside != moves.position) moves.speed = 0;
            moves.position = inside;
            if (helpers == 0 && moves.speed == 0 && inside == before) return; // it lies there
        }
    }
}
