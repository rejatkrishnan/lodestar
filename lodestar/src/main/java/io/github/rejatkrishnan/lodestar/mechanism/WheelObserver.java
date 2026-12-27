package io.github.rejatkrishnan.lodestar.mechanism;

import java.util.Arrays;

/**
 * Knows how fast a launcher wheel turns right now, and how fast it will turn when the next power reaches the motor.
 *
 * <p>When nobody has measured the wheel, its real top speed may be several times what anybody thinks. A single filter that begins so far off
 * can settle on something wrong. So at first it follows a few dozen imaginary wheels with different top speeds side by side, and goes by the
 * one that fits the readings best.
 */
final class WheelObserver extends MotorFilter {
    /** The model is off by about so many volts at a time, and by this share of every change in speed. */
    private static final double VOLTS = 0.1, SPEEDING = 0.03;

    /** Volts that the wheel may need more or less than the model says, by how many that changes within a second, and how many it can be. */
    private static final double LOAD = 0.5, WARMS = 0.15, MOST = 2;

    /** Seconds until new volts reach the motor. Most hubs and motors are close to one of the two. */
    private static final double[] DELAYS = {0.012, 0.026};

    /** The share by which the top speed of each imaginary wheel may be off. */
    private static final double GUESSED_SPEED = 0.1;

    /** As long as nobody has measured its top speed, it may be any of so many slower and faster ones, each so many times the one before. */
    private static final int SLOWER = 9, FASTER = 5;
    private static final double STEP = 1.25;

    /** One that fits the readings so much worse than another is wrong. The readings decide once all others are, or say nearly the same. */
    private static final double CLEAR = 8, SAME = 0.1;

    /** One that fits so much worse would only cost time. */
    private static final double HOPELESS = 40;

    // As long as nobody knows its top speed: imaginary wheels, each with another one. This one is whichever of them fits best.
    private WheelObserver[] guesses = {};
    private double surprise; // how badly the readings fit so far

    /** @param model with places in turns times 60, so that speeds are in RPM. Its weight and its top speed get better on the way. */
    WheelObserver(MotorModel model) {
        super(model);
        volts = VOLTS;
        speeding = SPEEDING;
        loads = LOAD;
        changes = WARMS;
        mostLoad = MOST;
    }

    /**
     * Begins with a new model, and a wheel that stands still.
     *
     * @param speedIsOffBy how far off its top speed usually is, as a logarithm. 0 if the model has been measured. Otherwise the weight and
     *     the delay in it are only guesses, too
     */
    void begin(double time, double place, double speedIsOffBy) {
        guesses = new WheelObserver[0];
        begin(time, place, speedIsOffBy == 0, speedIsOffBy == 0 ? 0 : GUESSED_SPEED);
        if (speedIsOffBy == 0) return;
        guesses = new WheelObserver[(SLOWER + 1 + FASTER) * DELAYS.length];
        for (int i = 0; i < guesses.length; i++) {
            MotorModel one = motor.copy();
            double slower = Math.pow(STEP, SLOWER - i / DELAYS.length);
            one.kV *= slower;
            one.kA *= slower;
            one.delay = DELAYS[i % DELAYS.length];
            guesses[i] = new WheelObserver(one);
            guesses[i].roughAs = this; // otherwise the one that believes in the smoothest wheel would win in the long run
            guesses[i].begin(time, place, false, GUESSED_SPEED);
            guesses[i].surprise = Math.pow(Math.log(slower) / speedIsOffBy, 2) / 2;
        }
    }

    @Override
    void read(double time, double place, double tick) {
        if (guesses.length == 0) super.read(time, place, tick);
        else if (time > readAt) compare(time, place, tick);
    }

    /** Goes by the imaginary wheel that fits all readings best, until there is no doubt any more. */
    private void compare(double time, double place, double tick) {
        WheelObserver best = guesses[0];
        for (WheelObserver one : guesses) {
            one.read(time, place, tick);
            if (one.surprise < best.surprise) best = one;
        }
        becomes(best);
        boolean clear = true;
        int left = 0;
        for (WheelObserver one : guesses) {
            if (one.surprise < best.surprise + CLEAR && Math.abs(Math.log(one.motor.kV / motor.kV)) > SAME) clear = false;
            if (one.surprise < best.surprise + HOPELESS) guesses[left++] = one;
        }
        if (clear) guesses = new WheelObserver[0];
        else if (left < guesses.length) guesses = Arrays.copyOf(guesses, left);
    }

    @Override
    void judge(double missed, double expected, double usual, boolean odd) {
        surprise += (Math.min(missed * missed / expected, ONCE) + Math.log(expected)) / 2;
        if (odd) surprise += LIMIT / 4;
    }

    @Override
    void standsAt(double time, double place) {
        for (WheelObserver one : guesses) one.standsAt(time, place);
        super.standsAt(time, place);
    }

    /**
     * Nobody could read the encoder for a while. Now it is here and about this fast.
     *
     * @param doubt by how much that speed may be off
     * @param tick one tick of the encoder
     */
    void goesOn(double time, double place, double speed, double doubt, double tick) {
        goesOn(time, place, speed, doubt);
        wrong[PLACE][PLACE] = blur(tick);
        for (WheelObserver one : guesses) one.goesOn(time, place, speed, doubt, tick);
    }

    /** It is here, and about as fast as the model says. The readings before have nothing to do with this one. */
    void isAt(double time, double place, double tick) {
        for (WheelObserver one : guesses) one.isAt(time, place, tick);
        follow(time);
        motor.position = place;
        for (int i = 0; i < ALL; i++) wrong[i][PLACE] = wrong[PLACE][i] = 0;
        wrong[PLACE][PLACE] = blur(tick);
        wrong[SPEED][SPEED] += Math.pow(LOSES * motor.speed, 2);
        fits();
    }

    /** Remembers the volts that the motor got. With none at all, the hub lets go of it. */
    void sent(double time, double given) {
        for (WheelObserver one : guesses) one.sent(time, given);
        sent(time, given == 0 ? NOTHING : given, 0);
    }

    /** How fast it will turn at this moment. */
    double speedAt(double time) {
        double nowAt = at, position = motor.position, speed = motor.speed;
        move(time);
        double then = motor.speed;
        at = nowAt;
        motor.position = position;
        motor.speed = speed;
        return then;
    }

    /** The speed may be off by about this much. */
    double doubt() {
        return Math.sqrt(wrong[SPEED][SPEED]);
    }
}
