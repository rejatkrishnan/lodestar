package io.github.rejatkrishnan.lodestar.mechanism;

import io.github.rejatkrishnan.lodestar.hardware.MotorIO;

/**
 * Finds the one motor without power among several that turn the same shaft. The others go on without it, only weaker, so nobody would notice
 * that before the match in which it matters.
 *
 * <p>While all of them push hard, each has to draw a lot. One that draws next to nothing then has lost its cable.
 */
final class PowerCheck {
    /** Volts more than a motor makes by itself. With so many it draws at least 3 amps. */
    private static final double HARD = 4;

    /** It asks one motor in each loop. So a push that changes by more than this share from one loop to the next is not the same for all of them. */
    private static final double CHANGES = 0.3;

    /** Seconds until such a push shows in the current, besides those that a motor takes to react. */
    private static final double SHOWS = 0.015;

    /** Seconds until it looks again. An answer takes as long as a third of a loop. */
    private static final double AGAIN = 3;

    /** Seconds after which it begins from scratch if nobody has asked it to look, because their hub did not answer. */
    private static final double PAUSE = 0.1;

    /**
     * A motor has no power if it draws less than this share of what the strongest one does, and that draws so many amps at least. A hub may
     * say almost 1 amp for a motor that draws nothing.
     */
    private static final double LITTLE = 0.35, MUCH = 1.5;

    private final MotorIO[] motors;
    private final String[] names;
    private final double[] drawn; // amps for each volt of the push, because that changes from one question to the next
    private final int[] restarts; // of their hubs
    private int next; // the motor that it asks next, one in each loop
    private double last, at, pushesSince, asksAt = -1e9;
    private int suspect = -1, dead = -1, revived = -1;

    PowerCheck(MotorIO[] all, String[] theirNames) {
        motors = all;
        names = theirNames;
        drawn = new double[all.length];
        restarts = new int[all.length];
    }

    /** Amps of the first motor that draws any. It says more about what the mechanism does than one that may have no power. */
    static double amps(MotorIO... motors) {
        double most = 0;
        for (int i = 0; i < motors.length && !(most > 0.2); i++) most = Math.max(most, motors[i].amps());
        return most;
    }

    /**
     * @param push volts that all motors get lately, without those that they make by themselves
     * @param delay seconds until new volts reach a motor
     */
    void see(double push, double delay, double time) {
        if (Math.abs(push) < HARD || Math.abs(push - last) > CHANGES * Math.abs(push) || time - at > PAUSE || hasRestarted()) {
            pushesSince = time;
            next = 0;
        }
        last = push;
        at = time;
        if (motors.length < 2 || time - pushesSince < delay + SHOWS || time < asksAt) return;
        drawn[next] = motors[next].amps() / Math.abs(push);
        if (++next < motors.length) return;
        next = 0;
        int least = 0, most = 0;
        for (int i = 0; i < motors.length; i++) {
            if (Double.isNaN(drawn[i])) return; // its hub does not answer
            if (drawn[i] < drawn[least]) least = i;
            if (drawn[i] > drawn[most]) most = i;
        }
        if (drawn[most] * HARD < MUCH) return;
        int found = drawn[least] < LITTLE * drawn[most] ? least : -1;
        if (found != suspect) { // to be sure, it looks once more
            suspect = found;
            return;
        }
        if (dead >= 0 && found != dead) revived = dead;
        dead = found;
        asksAt = time + AGAIN;
    }

    /** The hub of one of them was without power. So that motor has only just got the same volts as the others again. */
    private boolean hasRestarted() {
        boolean any = false;
        for (int i = 0; i < motors.length; i++) {
            any |= restarts[i] != motors[i].restarts();
            restarts[i] = motors[i].restarts();
        }
        return any;
    }

    /**
     * The same for motors that a check has turned on, one after the other or all at once.
     *
     * @param drew the most that each of them has drawn while it pushed as hard as the others, in amps
     * @return the one without power, or -1
     */
    static int dead(double[] drew) {
        int least = 0, most = 0;
        for (int i = 1; i < drew.length; i++) {
            if (drew[i] < drew[least]) least = i;
            if (drew[i] > drew[most]) most = i;
        }
        return drew[most] >= MUCH && drew[least] < LITTLE * drew[most] ? least : -1;
    }

    /** What to say about that, or null. */
    String problem(String mechanism) {
        if (dead >= 0) {
            return mechanism + "'s motor \"" + names[dead] + "\" gets no power. Check its cable. Until then " + mechanism + " is weaker.";
        }
        return revived < 0 ? null : mechanism + "'s motor \"" + names[revived] + "\" got no power for a moment. Check its cable.";
    }
}
