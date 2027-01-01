package io.github.rejatkrishnan.lodestar.mechanism;

import io.github.rejatkrishnan.lodestar.hardware.MotorIO;

/**
 * Notices an encoder that does not say what its mechanism does, because its cable is off, or because it counts down when the motor pushes
 * up. A controller that believes such an encoder pushes harder and harder, the wrong way or for no reason.
 *
 * <p>A mechanism that something blocks looks the same as one whose encoder has come off. The current of the motor tells them apart: a
 * blocked motor draws a lot more than one that turns. And one whose own cable is off draws nothing at all.
 */
final class EncoderWatch {
    private static final double HARD = 5, GENTLE = 2; // volts more than it takes to hold the mechanism
    private static final double LONG = 0.15; // seconds of hard pushes each way, after which anything has moved by a few ticks
    private static final double NEVER = 0.4; // the same for pushes one way only, when it has never moved at all
    private static final double PROVES = 0.1; // the same after it has jumped
    private static final double LATE = 0.05; // seconds after which a new push shows in the speed
    private static final double FASTER = 1; // a speed, in the volts that the motor makes by itself then

    /** Ticks that have to be missing before it asks for the current. A loose cable can bring a single tick now and then. */
    private static final double MISSING = 6;

    /** Seconds until it asks again. The answer takes as long as a third of a loop. */
    private static final double SOON = 0.02, LATER = 0.25;

    /** Amps that a motor draws at 12 V when something blocks it. A small one, such as the Core Hex, turns its encoder slower than this. */
    private static final double BLOCKED = 9, SMALL_BLOCKED = 4, SMALL = 1000;

    private final MotorIO motor;
    private final MotorIO[] motors;
    private final Push hard = new Push(), any = new Push();
    private double ticks, up, down; // how long it has been pushed hard each way since it was here
    private double trembles, slow; // by so many volts the speed may be wrong, and so many seconds more all of this takes because of that
    private double inVain; // how long it has been pushed to where there is room, before it has counted at all
    private double proves; // so many seconds of hard pushes have to show that it counts, because it has jumped. Or 0
    private boolean silent, backward, sure;

    private double asksAt, patience = SOON; // when to ask next for the current, and how long to wait after that
    private double last = Double.MAX_VALUE; // what it said the last time
    private int turns, nothing, something; // how often in a row it said that the motor turns, that it draws nothing, or that it draws something
    private boolean noPower, hadNone;
    private int blocked; // the way it was pushed when its motor drew too much for one that turns. That goes for as long as the push does

    /** @param all motors of the mechanism. The first one's encoder is the one that counts */
    EncoderWatch(MotorIO... all) {
        motors = all;
        motor = all[0];
        ticks = motor.ticks();
    }

    /** A push that goes on, and how fast the mechanism was when that began to show. */
    private static final class Push {
        private int way;
        private double lasts, speedThen;
        private boolean fromRest;

        /**
         * 1 when this push makes it move, -1 when it moves against the push and gets faster, and 0 as long as nobody can tell.
         *
         * @param least a speed that surely is one, like the speed itself in volts
         */
        int brings(int newWay, double speed, double least, double seconds) {
            if (newWay != way) {
                way = newWay;
                lasts = 0;
                fromRest = Math.abs(speed) < least / 4;
            } else {
                lasts += seconds;
            }
            if (lasts == 0 || lasts < LATE && !fromRest) speedThen = speed; // it still goes on from the push before
            double now = way * speed, faster = now - way * speedThen;
            return Math.min(now, faster) > least ? 1 : Math.max(now, faster) < -least ? -1 : 0;
        }
    }

    /**
     * Compares what the encoder says with what the motor did.
     *
     * @param speed how fast it says that the mechanism moves, in the volts that the motor makes by itself then
     * @param push the volts that the motor has got lately
     * @param hold the volts that would just hold the mechanism against gravity
     * @param hasRoom whether it can move the way it is pushed, as far as anybody knows
     * @param seconds since the last time
     */
    void see(double speed, double push, double hold, boolean hasRoom, double seconds) {
        double now = motor.ticks();
        hadNone |= noPower;
        if (Math.abs(now - ticks) > (trembles > 0 ? MISSING : 1.5)) { // a loose cable can bring a single tick now and then
            ticks = now;
            up = down = blocked = 0;
            inVain = Double.NaN;
            proves = 0;
        }
        double more = Math.abs(push) - Math.abs(hold);
        int way = (int) Math.signum(push);
        if (more > HARD) {
            if (way > 0) up += seconds;
            else down += seconds;
            if (hasRoom || proves > 0) inVain += seconds;
        }
        if (way != blocked) blocked = 0;
        if (noPower || blocked != 0) { // that says nothing about the encoder
            up = down = 0;
            if (inVain > 0) inVain = 0;
        }
        // If nobody can tell the current, something may hold it. Only when it doesn't move the other way either, that is clear.
        silent = up > LONG + slow && down > LONG + slow || proves > 0 && inVain > proves + slow
                || inVain > NEVER + slow && (silent || !Double.isNaN(PowerCheck.amps(motors)));
        // Nothing gets faster against a hard push. Later in a match a heavy robot may hang on it, but by then this is settled.
        double least = FASTER + 2 * trembles;
        if (any.brings(more > GENTLE ? way : 0, speed, least, seconds) > 0) sure = true;
        if (hard.brings(more > HARD ? way : 0, speed, least, seconds) >= 0 || sure || noPower) return;
        noPower = PowerCheck.amps(motors) < 0.1; // it falls, and the motor cannot help it
        backward = !noPower;
    }

    /**
     * Asks for the current of the motor if that can tell what is wrong.
     *
     * @param given the volts that the motor has got for a moment now
     * @param battery the voltage of the battery
     * @param own the volts that the motor makes by itself, if the mechanism moves as the model says
     * @param missing the ticks that should have come since the last one, or NaN if it is clear that the encoder does not count
     * @param fastest speed of the encoder, in ticks per second
     * @return whether the mechanism moves and its encoder does not count
     */
    boolean movesUnseen(double given, double battery, double own, double missing, double fastest, double time) {
        boolean clear = Double.isNaN(missing);
        if (missing < MISSING) {
            turns = nothing = 0;
            patience = SOON;
            last = Double.MAX_VALUE;
            if (!noPower) return clear;
        }
        // Nobody knows for sure whether a hub measures the current of the motor, or the one of the battery, which is this share of it.
        double share = Math.abs(given) / battery, most = (fastest < SMALL ? SMALL_BLOCKED : BLOCKED) * Math.abs(given) / 12;
        double turning = share * most * (1 - own / given); // what it draws at least if it moves like that
        boolean tells = share > 0.3 && own * given >= 0 && (clear ? turning > 0.3 * most : own / given > 0.3 || noPower);
        if (time < asksAt || !tells) return clear;
        double amps = PowerCheck.amps(motors);
        if (Double.isNaN(amps)) { // nobody can tell
            patience = Math.min(LATER, 1.5 * patience);
            asksAt = time + patience;
            return clear && !noPower;
        }
        nothing = turning > 0.5 && amps < 0.2 * turning ? nothing + 1 : 0;
        something = nothing == 0 && amps >= 0.2 ? something + 1 : 0;
        noPower = nothing > 1 || noPower && something < 2;
        boolean little = amps < 0.6 * share * most;
        turns = nothing == 0 && !noPower && little ? turns + 1 : 0;
        blocked = little ? 0 : (int) Math.signum(given);
        if (clear || noPower || !(amps < 0.95 * last)) patience = Math.min(LATER, 1.5 * patience); // while it gets faster, it draws less
        last = amps;
        asksAt = turns + nothing == 1 || noPower && something == 1 ? time : time + patience; // to be sure, it asks twice
        return clear ? !noPower : turns > 1;
    }

    /** Nobody could read the encoder for a while, so whatever was odd before that begins anew. */
    void goesOn() {
        ticks = motor.ticks();
        up = down = 0;
        hard.way = any.way = 0;
        turns = nothing = something = 0;
        last = Double.MAX_VALUE;
    }

    /**
     * An encoder of its own tells small angles apart less well, and an analog one always trembles a little.
     *
     * @param volts by which its speed may be wrong at a standstill, the ones for 60 ticks per second
     */
    void trembles(double volts) {
        trembles = volts;
        slow = volts / 30; // so it has gone 12 ticks, even if it is only half as fast as it could be
    }

    /** So many seconds more than others it takes until it surely has counted after a push. */
    double slow() {
        return slow;
    }

    /** What it says has jumped. So hard pushes have to show soon that it still counts. */
    void hasJumped() {
        goesOn();
        inVain = 0;
        proves = PROVES;
    }

    /** It was pushed hard, and has not counted. */
    boolean isSilent() {
        return silent;
    }

    /** It was pushed one way for a while, and has never counted since the program began. */
    boolean hasNeverCounted() {
        return inVain > LONG + slow;
    }

    /** It counts down when the motor pushes up. */
    boolean isBackward() {
        return backward;
    }

    /** The motor's own cable is off, or was when it was pushed last. */
    boolean hasNoPower() {
        return noPower;
    }

    /** Its cable was off at some time, so it may well come off again. */
    boolean hadNoPower() {
        return hadNone;
    }
}
