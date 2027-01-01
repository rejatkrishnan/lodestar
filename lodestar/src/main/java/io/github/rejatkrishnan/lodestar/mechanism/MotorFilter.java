package io.github.rejatkrishnan.lodestar.mechanism;

import java.util.Arrays;

/**
 * Follows a motor and what it moves, and says how far off that may be.
 *
 * <p>One reading of the encoder says little about the speed. It is up to half a tick off, and a little older or younger than the hub says,
 * which is another tick at full speed. So this is a Kalman filter. It follows a model of the motor, knows how far off that can be by now, and
 * believes each reading only as much as it deserves. On the way it finds out how heavy the mechanism is, how fast its motor can move it, and
 * how many volts hold it back that the model knows nothing about.
 *
 * <p>When something other than the motor changes the speed, the readings no longer fit. From then on it knows nothing about the speed but what
 * the newest readings say.
 */
abstract class MotorFilter {
    /** Seconds that a reading is too early or too late, usually and at most. */
    private static final double LATE = 0.0004, NEVER = 0.002;

    /** Whatever is wrong with the model stays about the same for so many seconds. */
    private static final double LASTS = 0.1;

    /** How far off the reaction time of the motor may be, in seconds, if it has been measured, and if it is a guess. */
    private static final double DELAY = 0.002, GUESSED_DELAY = 0.006;

    /** The same for the weight, as a share of it. Whatever has just been corrected is still off by this share of the correction. */
    private static final double WEIGHT = 0.05, GUESSED_WEIGHT = 0.7, UNSURE = 0.3;

    /** No reading is believed to be off by more than so many times the usual. */
    private static final double ODD = 2.5;

    /** How odd the readings have to be together before the motor can't be the only explanation, and how much one of them counts at most. */
    static final double LIMIT = 16, ONCE = 10;

    /** The share of its speed that a game piece usually takes away, or that something else adds. */
    static final double LOSES = 0.1, GAINS = 0.05;

    /** Volts that are too few to do anything. In the model of the motor, none at all would brake it. */
    static final double NOTHING = 1e-9;

    private static final int HISTORY = 64;
    static final int PLACE = 0, SPEED = 1, LOADED = 2, LIGHT = 3, SLOW = 4, ALL = 5;

    final MotorModel motor;

    // What is usual for this kind of mechanism.
    double volts, share, speeding; // the model is off by so many volts at a time, by this share of those at work, and of every change in speed
    double loads, changes, mostLoad; // volts of the load, by how many it changes within a second, and how many it can be at most
    double jumps; // volts by which the load changes when something other than the motor changes the speed
    boolean turnsBack; // false if nothing makes it move backward

    /** How rough a mechanism runs has nothing to do with what anybody thinks about it. So those that are compared ask the one that fits best. */
    MotorFilter roughAs = this;

    private boolean measured; // the weight and the delay in the model, not guessed
    private double guess, guessedSlow, most; // the weight and the volts for one unit per second at first, and by which factor they may be wrong
    double at, readAt; // up to when it has followed the model, and when it took the last reading

    /**
     * How far off the place, the speed, the load, the lightness, and the volts for one unit per second may be: their variances, and what they
     * have in common.
     */
    final double[][] wrong = new double[ALL][ALL];
    private final double[] toPlace = new double[ALL], toSpeed = new double[ALL]; // what each of these errors adds until the next reading
    private final double[] was = new double[ALL];

    private double oddness, side; // of the last readings together, and on which side of the model they are
    private double fittedAt, oddAt, loadThen, weightThen, slowThen; // the last reading that did fit, the first one that did not, and what was known then

    private final double[] sentAt = new double[HISTORY], sentVolts = new double[HISTORY], sentHold = new double[HISTORY];
    private int sent;
    private double steps; // changes of the volts that have reached the motor on the way, squared
    private double hardest; // the most volts that have pushed it on the way
    private boolean coasts; // since the last of them

    /** Volts that it needs more than the model says, such as for cold bearings. */
    double load;

    /** When something has changed its speed that was not the motor. */
    double changed = -1e9;

    /** @param model its weight and its top speed get better on the way */
    MotorFilter(MotorModel model) {
        motor = model;
        toPlace[PLACE] = 1;
    }

    /**
     * Begins with the model as it is now, and a mechanism that stands still.
     *
     * @param isMeasured whether somebody has measured the weight and the delay in the model, or guessed them
     * @param speedIsOffBy the share by which its top speed usually is off, or 0 if that has been measured, too
     */
    final void begin(double time, double place, boolean isMeasured, double speedIsOffBy) {
        measured = isMeasured;
        guess = motor.kA;
        guessedSlow = motor.kV;
        most = measured ? 1.5 : 5;
        load = 0;
        for (double[] row : wrong) Arrays.fill(row, 0);
        wrong[LOADED][LOADED] = loads * loads;
        wrong[LIGHT][LIGHT] = Math.pow(measured ? WEIGHT : GUESSED_WEIGHT, 2);
        wrong[SLOW][SLOW] = Math.pow(speedIsOffBy * motor.kV, 2);
        standsAt(time, place);
    }

    /** Takes over everything that another one knows. */
    final void becomes(MotorFilter other) {
        motor.kV = other.motor.kV;
        motor.kA = other.motor.kA;
        motor.delay = other.motor.delay;
        motor.position = other.motor.position;
        motor.speed = other.motor.speed;
        measured = other.measured;
        guess = other.guess;
        guessedSlow = other.guessedSlow;
        most = other.most;
        load = other.load;
        for (int i = 0; i < ALL; i++) System.arraycopy(other.wrong[i], 0, wrong[i], 0, ALL);
        at = other.at;
        readAt = other.readAt;
        oddness = other.oddness;
        side = other.side;
        fittedAt = other.fittedAt;
        oddAt = other.oddAt;
        loadThen = other.loadThen;
        weightThen = other.weightThen;
        slowThen = other.slowThen;
        coasts = other.coasts;
        changed = other.changed;
    }

    /** It stands still here. */
    void standsAt(double time, double place) {
        at = time;
        motor.position = place;
        motor.speed = 0;
        for (int i = 0; i < ALL; i++) wrong[i][PLACE] = wrong[PLACE][i] = wrong[i][SPEED] = wrong[SPEED][i] = 0;
        fits();
    }

    /** Nobody could read the encoder for a while. Now it is here and about this fast. What is known about its weight and its load is still true. */
    void goesOn(double time, double place, double speed, double doubt) {
        standsAt(time, place);
        motor.speed = speed;
        wrong[SPEED][SPEED] = doubt * doubt;
    }

    /** From now on, the readings fit. */
    final void fits() {
        fittedAt = readAt = at;
        oddness = side = 0;
    }

    /**
     * Remembers what the motor got.
     *
     * @param given in volts. None at all brakes it
     * @param hold the volts that would just hold the mechanism against gravity
     */
    final void sent(double time, double given, double hold) {
        int last = (sent + HISTORY - 1) % HISTORY;
        if (sent > 0 && given == sentVolts[last] && hold == sentHold[last]) return;
        sentAt[sent % HISTORY] = time;
        sentVolts[sent % HISTORY] = given;
        sentHold[sent++ % HISTORY] = hold;
    }

    /** Goes by the model alone until this moment. */
    final void follow(double time) {
        double seconds = time - at, before = motor.speed, place = motor.position;
        if (seconds <= 0) return;
        steps = hardest = 0;
        move(time);
        // As long as the motor pushes, the volts that it makes by itself let a wrong speed fade away.
        double gained = motor.speed - before, fades = coasts ? 1e-3 : Math.max(1e-3, seconds * motor.kV / motor.kA);
        double stays = Math.exp(-fades), mean = (1 - stays) / fades;
        toSpeed[SPEED] = stays;
        toPlace[SPEED] = seconds * mean;
        toSpeed[LOADED] = -seconds * mean / motor.kA;
        toPlace[LOADED] = -seconds * seconds * (1 - mean) / fades / motor.kA;
        toSpeed[LIGHT] = gained * stays / mean;
        toPlace[LIGHT] = gained * seconds * (mean - stays) / (fades * mean);
        double spins = coasts ? 0 : (motor.position - place) / seconds;
        toSpeed[SLOW] = toSpeed[LOADED] * spins;
        toPlace[SLOW] = toPlace[LOADED] * spins;
        for (int j = 0; j < ALL; j++) {
            double places = 0, speeds = 0;
            for (int k = 0; k < ALL; k++) {
                places += toPlace[k] * wrong[k][j];
                speeds += toSpeed[k] * wrong[k][j];
            }
            wrong[PLACE][j] = places;
            wrong[SPEED][j] = speeds;
        }
        for (double[] row : wrong) {
            double places = 0, speeds = 0;
            for (int k = 0; k < ALL; k++) {
                places += row[k] * toPlace[k];
                speeds += row[k] * toSpeed[k];
            }
            row[PLACE] = places;
            row[SPEED] = speeds;
        }
        MotorModel usual = roughAs.motor;
        double busy = Math.max(hardest, usual.kV * Math.abs(usual.speed)), off = Math.hypot(volts, share * busy) / usual.kA;
        double less = speeding * gained / seconds, late = (measured ? DELAY : GUESSED_DELAY) / motor.kA;
        mayChange(2 * LASTS * (off * off + less * less) * seconds + steps * late * late, seconds, 0);
        wrong[LOADED][LOADED] += Math.pow(changes * motor.kA / usual.kA, 2) * seconds;
    }

    /** Something may have changed the speed by this much, squared, at any moment between so many seconds ago and so many. */
    private void mayChange(double much, double from, double to) {
        wrong[SPEED][SPEED] += much;
        wrong[PLACE][SPEED] += much * (from + to) / 2;
        wrong[SPEED][PLACE] = wrong[PLACE][SPEED];
        wrong[PLACE][PLACE] += much * (from * from + from * to + to * to) / 3;
    }

    /**
     * Takes a new reading.
     *
     * @param tick one tick of the encoder
     */
    void read(double time, double place, double tick) {
        if (time <= readAt) return;
        double before = readAt;
        follow(time);
        readAt = time;
        double missed = place - motor.position, blur = blur(tick), expected = wrong[PLACE][PLACE] + blur, usual = expected;
        boolean odd = isOdd(missed, missed * missed / expected, before, tick);
        if (odd) {
            double most = (missed * motor.speed < 0 ? LOSES : GAINS) * Math.abs(motor.speed) + 10 * tick;
            mayChange(most * most, at - fittedAt, at - oddAt);
            wrong[LOADED][LOADED] += jumps * jumps;
            usual = wrong[PLACE][PLACE] + blur;
            load = loadThen; // the odd readings before this one had nothing to do with what was known
            motor.kA = weightThen;
            motor.kV = slowThen;
            changed = at;
            fits();
        }
        judge(missed, expected, usual, odd);
        if (!odd) {
            double most = ODD * Math.sqrt(usual);
            missed = Math.max(-most, Math.min(most, missed));
        }
        correct(missed, usual);
    }

    /** How far off a reading usually is, squared. It is up to half a tick off, and comes a little too early or too late. */
    final double blur(double tick) {
        double late = LATE * motor.speed;
        return tick * tick / 12 + late * late;
    }

    /**
     * What a reading says about how well this one fits.
     *
     * @param missed how far off the model was
     * @param expected how far off it should have been, squared
     * @param usual the same, but when something else has pushed it, that is taken into account
     * @param odd whether something else must have pushed it
     */
    abstract void judge(double missed, double expected, double usual, boolean odd);

    /** Whether something other than the motor must have changed its speed. */
    private boolean isOdd(double missed, double squares, double before, double tick) {
        double odd = squares - 2;
        if (missed * side < 0 || oddness + odd <= 0) {
            fits();
            if (odd <= 0) return false;
            fittedAt = before;
        }
        if (oddness == 0) {
            oddAt = at;
            loadThen = load;
            weightThen = motor.kA;
            slowThen = motor.kV;
        }
        oddness += Math.min(odd, ONCE);
        side = Math.signum(missed);
        if (oddness > LIMIT) return true;
        if (odd < ONCE || Math.abs(missed) < NEVER * Math.abs(motor.speed) + 3 * tick) return false;
        oddAt = at;
        return true;
    }

    /** Believes a reading as much as it deserves. */
    private void correct(double missed, double usual) {
        System.arraycopy(wrong[PLACE], 0, was, 0, ALL);
        motor.position += wrong[PLACE][PLACE] / usual * missed;
        motor.speed += wrong[SPEED][PLACE] / usual * missed;
        if (!turnsBack) motor.speed = Math.max(0, motor.speed);
        load = Math.max(-mostLoad, Math.min(mostLoad, load + wrong[LOADED][PLACE] / usual * missed));
        double heavy = motor.kA, light = 1 + Math.max(-0.5, Math.min(4, wrong[LIGHT][PLACE] / usual * missed));
        motor.kA = Math.max(guess / most, Math.min(guess * most, heavy / light));
        motor.kV = Math.max(guessedSlow / most, Math.min(guessedSlow * most, motor.kV + wrong[SLOW][PLACE] / usual * missed));
        for (int i = ALL - 1; i >= 0; i--) {
            double share = wrong[i][PLACE] / usual;
            for (int j = 0; j < ALL; j++) wrong[i][j] -= share * was[j];
        }
        double lighter = heavy / motor.kA;
        for (int i = 0; i < ALL; i++) {
            wrong[i][LIGHT] /= lighter;
            wrong[LIGHT][i] /= lighter;
        }
        wrong[LIGHT][LIGHT] += Math.pow(UNSURE * (1 - 1 / lighter), 2);
    }

    /** Follows the model until this moment, with the volts that reach the motor on the way. */
    final void move(double until) {
        int next = Math.max(0, sent - HISTORY + 1);
        while (next < sent && sentAt[next % HISTORY] + motor.delay <= at) next++;
        while (at < until) {
            double end = next < sent ? Math.min(until, sentAt[next % HISTORY] + motor.delay) : until;
            double given = next > 0 ? sentVolts[(next - 1) % HISTORY] : NOTHING, hold = next > 0 ? sentHold[(next - 1) % HISTORY] : 0;
            motor.move(given, load + hold, end - at);
            if (end < until) {
                double step = sentVolts[next % HISTORY] - given;
                steps += step * step;
            }
            hardest = Math.max(hardest, Math.abs(given - hold));
            coasts = !motor.brakesItself && given * motor.speed > 0 && Math.abs(given) < motor.kV * Math.abs(motor.speed);
            at = end;
            next++;
        }
    }
}
