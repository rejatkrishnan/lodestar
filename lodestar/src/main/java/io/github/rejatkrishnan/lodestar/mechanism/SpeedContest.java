package io.github.rejatkrishnan.lodestar.mechanism;

import java.util.Arrays;

/**
 * Goes on finding out how fast a motor can move its mechanism after the first push, while that goes about its work.
 *
 * <p>The {@link SpeedFinder} has to decide within a tenth of a second, and some mechanisms look alike for longer than that. A hub lets a
 * motor coast as soon as it gets fewer volts than it makes by itself. So a slow arm whose encoder counts three times finer than the motor's
 * own looks like a light one with the motor's own at first: both speed up, and then go on by themselves.
 *
 * <p>So a dozen imaginary mechanisms with different top speeds get the same volts as the real one from its first push on. Each of them
 * follows the encoder as well as it can, and finds out how heavy it has to be for that, and what holds it back. The one that is surprised
 * least is most like the real one.
 */
final class SpeedContest {
    /** So many of them are slower than the type of the motor says, and so many faster, each so many times the one before. */
    private static final int SLOWER = 3, FASTER = 9;
    private static final double STEP = 1.7;

    /** The share by which the top speed of each may be off: with the motor's own encoder, and with another one. */
    private static final double TYPE = 0.1, ANOTHER = 0.4;

    /** How unlikely another encoder is, and how many times finer it usually counts, and by how much that varies. Both as logarithms. */
    private static final double RARE = 3, FINER = 1, VARIES = 1.5;

    /** The same for a mechanism that surely has another one. */
    private static final double SURELY_FINER = 0.5, SURELY_VARIES = 0.7;

    /** So much worse than the best one has to be what it goes by now before it goes by the best one, and all others before that is settled. */
    private static final double SURE = 9, OVER = 8;

    /** One that is so much worse than the best would only cost time. */
    private static final double HOPELESS = 40;

    /** Top speeds that differ by less than this share are the same, and one that is known this well is exact enough. */
    private static final double SAME = 0.2, ENOUGH = 0.1;

    /**
     * At one speed, nobody can tell a slower mechanism from a heavier load. So it only counts how well they fit while the speed is off by more
     * than this share from what it was on average for about so many seconds.
     */
    private static final double STEADY = 0.1, LATELY = 0.3;

    /** Without a tick for so many seconds, it stands still. */
    private static final double STILL = 0.15;

    /** How unlikely it is that something holds it for less than that. As a logarithm. */
    private static final double HELD = 3;

    private One[] all = new One[1 + SLOWER + FASTER]; // first the one with the motor's own encoder
    private One best;
    private double counted, countedAt, at; // the last tick, and the last reading
    private double lately; // how fast it has been
    private boolean chosen, settled;

    /**
     * @param typeSays the volts for one unit per second, as the type of the motor says
     * @param gravityKnown whether somebody has said how heavy it is
     * @param pulls the volts that gravity usually takes at this place, if nobody has said that
     * @param surelyAnother whether it surely has another encoder, see {@link SpeedFinder}
     */
    SpeedContest(double time, double position, double typeSays, boolean gravityKnown, double pulls, boolean surelyAnother) {
        for (int i = 0; i < all.length; i++) {
            double finer = Math.log(STEP) * (i <= SLOWER ? -i : i - SLOWER), rare;
            if (surelyAnother) rare = square((finer - SURELY_FINER) / SURELY_VARIES) / 2;
            else rare = i == 0 ? 0 : RARE + square((finer - FINER) / VARIES) / 2;
            all[i] = new One(typeSays * Math.exp(-finer), rare, gravityKnown);
            all[i].begin(time, position, false, i == 0 && !surelyAnother ? TYPE : ANOTHER);
            all[i].load = gravityKnown ? 0 : pulls;
            all[i].remembers();
        }
        best = all[0];
        counted = position;
        at = countedAt = time;
    }

    private static double square(double x) {
        return x * x;
    }

    /** Remembers what the motor got, see {@link MotorFilter#sent}. */
    void sent(double time, double volts, double hold) {
        for (One one : all) one.sent(time, volts, hold);
    }

    /** Takes a new reading of the encoder. */
    void read(double time, double position, double tick) {
        double before = at, place = counted;
        boolean counts = Math.abs(position - counted) > 0.5 * tick, waited = at > countedAt, stood = at - countedAt > STILL;
        if (counts) {
            counted = position;
            countedAt = time;
        }
        double speed = best.motor.speed;
        lately += (1 - Math.exp((at - time) / LATELY)) * (speed - lately);
        at = time;
        for (One one : all) {
            one.roughAs = best;
            one.counts = Math.abs(speed - lately) > STEADY * Math.abs(speed);
            if (time - countedAt > STILL) one.goesOnFrom(time, position, 0, 0);
            else one.read(time, position, tick);
        }
        if (!counts) return;
        if (waited) letsGo(stood, before, place);
        for (One one : all) one.remembers();
    }

    /**
     * It has not counted for a while, and now it does. If one of them can't explain that by itself, something has held it until now.
     *
     * @param stood whether it has stood still, so that all of them begin anew
     * @param before when it was still at this place
     */
    private void letsGo(boolean stood, double before, double place) {
        double most = Double.MAX_VALUE;
        for (One one : all) most = Math.min(most, one.fitsWorse() + HELD);
        if (stood) most = 0;
        for (One one : all) if (stood || one.fitsWorse() > most) one.wasHeld(most, before, place, at, counted);
    }

    /**
     * The readings before have nothing to do with the next one. Now it is here and about this fast.
     *
     * @param tick one tick of the encoder, or 0 if it stands still
     */
    void goesOn(double time, double position, double speed, double tick) {
        lately = speed;
        for (One one : all) one.goesOnFrom(time, position, speed, 0.2 * Math.abs(speed) + 20 * tick);
    }

    /**
     * Looks for the one that is most like the real mechanism.
     *
     * @param kV the volts for one unit per second that the mechanism goes by now
     * @return true if it should go by that one from now on
     */
    boolean knowsBetter(double kV) {
        if (settled || at != countedAt) return false;
        One near = best = all[0];
        for (One one : all) {
            if (one.misfit < best.misfit) best = one;
            if (one.differs(kV) < near.differs(kV)) near = one;
        }
        double same = Math.max(SAME, near.differs(kV)), now = Double.MAX_VALUE;
        boolean clear = true;
        for (One one : all) {
            if (one.differs(kV) <= same) now = Math.min(now, one.misfit);
            if (one.differs(best.motor.kV) > SAME && one.misfit < best.misfit + OVER) clear = false;
        }
        int left = 0;
        for (One one : all) if (one.misfit < best.misfit + HOPELESS) all[left++] = one;
        if (left < all.length) all = Arrays.copyOf(all, left);
        if (best.differs(kV) <= same ? chosen : now - best.misfit >= SURE) chosen = true;
        else {
            settled = clear && best.differs(kV) <= same;
            return false;
        }
        settled = clear && best.doubt() < ENOUGH;
        return true;
    }

    /** True when there is nothing more to find out. */
    boolean isSettled() {
        return settled;
    }

    /** Volts for one unit per second, and for one more in each second, of the one that is most like the real mechanism. */
    double kV() {
        return best.motor.kV;
    }

    double kA() {
        return best.motor.kA;
    }

    /** The share by which {@link #kV} may still be wrong. */
    double doubt() {
        return Math.max(0.03, best.doubt());
    }

    /** The share by which {@link #kA} may still be wrong. */
    double doubtsWeight() {
        return Math.max(0.05, Math.sqrt(best.wrong[MotorFilter.LIGHT][MotorFilter.LIGHT]));
    }

    /** One of the imaginary mechanisms. */
    private static final class One extends MotorFilter {
        /** For most mechanisms: seconds to get going, friction in volts, the share that the gears lose, and seconds until new volts arrive. */
        private static final double SETTLES = 0.11, FRICTION = 0.7, LOSS = 0.1, DELAY = 0.02;

        /** How rough it runs is not known. Before the first reading, that is as sure as after so many usual ones. */
        private static final double USUAL = 4;

        private final double rare;
        private double misses, spread; // of all readings: how far off they were, and how far off they could have been
        private int readings;

        boolean counts; // whether the next reading says something about how well it fits

        /** How badly the readings fit so far. As nobody knows how rough it runs, only how far they are off compared with each other counts. */
        double misfit;

        /** What it knew at the last tick. Nobody knows whether it has really moved on as it thinks before the next one. */
        private One then;

        One(double kV, double unlikely, boolean gravityKnown) {
            super(new MotorModel());
            motor.kV = kV;
            motor.kA = SETTLES * kV;
            motor.kS = FRICTION;
            motor.loss = LOSS;
            motor.delay = DELAY;
            rare = misfit = unlikely;
            volts = 0.1;
            share = 0.08; // so somebody who bumps into it matters less while it is fast
            speeding = 0.05;
            loads = gravityKnown ? 1 : 1.5;
            changes = 1;
            mostLoad = 8;
            jumps = 3;
            turnsBack = true;
        }

        void remembers() {
            if (then == null) then = new One(1, 0, true);
            then.knowsAsMuchAs(this);
        }

        private void knowsAsMuchAs(One other) {
            becomes(other);
            misses = other.misses;
            spread = other.spread;
            readings = other.readings;
            misfit = other.misfit;
        }

        /** By how much it fits worse than at the last tick. */
        double fitsWorse() {
            return misfit - then.misfit;
        }

        /** Something has held it at one place since the last tick, and let it go after the reading before this one. That fits so much worse. */
        void wasHeld(double worse, double before, double place, double now, double here) {
            int many = readings;
            goesOnFrom(before, place, 0, 0);
            misses = (misses + USUAL) * (many + USUAL) / (readings + USUAL) - USUAL; // that says nothing about how rough it runs
            readings = many;
            misfit += worse;
            spread = misfit - rare - (readings + USUAL) / 2 * Math.log(misses + USUAL);
            follow(now);
            // How fast it is by now depends only on how hard it is pushed, and on how far it has come. Nobody has to know since when.
            double push = motor.speed / (now - before), squares = 2 * push * (here - place), speed = Math.sqrt(Math.max(0, squares));
            goesOn(now, here, Math.signum(push) * speed, squares > 0 ? speed / 2 : Math.abs(here - place) / (now - before));
        }

        /** It is here now, and what it has learned since the last tick was wrong. */
        void goesOnFrom(double time, double place, double speed, double doubt) {
            knowsAsMuchAs(then);
            goesOn(time, place, speed, doubt);
        }

        @Override
        void judge(double missed, double expected, double usual, boolean odd) {
            if (!counts) return;
            misses += Math.min(missed * missed / usual, ONCE);
            spread += Math.log(usual) / 2 + (odd ? LIMIT / 4 : 0);
            readings++;
            misfit = rare + spread + (readings + USUAL) / 2 * Math.log(misses + USUAL);
        }

        /** By which share its top speed differs from this one. */
        double differs(double kV) {
            return Math.abs(Math.log(motor.kV / kV));
        }

        double doubt() {
            return Math.sqrt(wrong[SLOW][SLOW]) / motor.kV;
        }
    }
}
