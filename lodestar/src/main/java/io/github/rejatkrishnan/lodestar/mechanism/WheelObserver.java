package io.github.rejatkrishnan.lodestar.mechanism;

import java.util.Arrays;

/**
 * Knows how fast a launcher wheel turns right now, and how fast it will turn when the next power reaches the motor.
 *
 * <p>One reading of the encoder says little about that. It is up to half a tick off, and a little older or younger than the hub says, which
 * is another tick at full speed. So this is a Kalman filter. It follows a model of the motor, knows how far off that can be by now, and
 * believes each reading only as much as it deserves. On the way it finds out how heavy the wheel is, and how many volts its bearings and a
 * warm motor cost.
 *
 * <p>When a game piece goes through the wheel, the readings no longer fit. From then on it knows nothing about the speed but what the newest
 * readings say.
 */
final class WheelObserver {
    /** Seconds that a reading is too early or too late, usually and at most. */
    private static final double LATE = 0.0004, NEVER = 0.002;

    /** The model is off by about so many volts at a time, for about so many seconds, and by this share of every change in speed. */
    private static final double VOLTS = 0.1, LASTS = 0.1, SPEEDING = 0.03;

    /** How far off the reaction time of the motor may be, in seconds, if it has been measured, and if it is a guess. */
    private static final double DELAY = 0.002, GUESSED_DELAY = 0.01;

    /** The same for the weight, as a share of it. Whatever has just been corrected is still off by this share of the correction. */
    private static final double WEIGHT = 0.05, GUESSED_WEIGHT = 0.7, UNSURE = 0.3;

    /** Volts that the wheel may need more or less than the model says, and by how many that changes within a second. */
    private static final double LOAD = 0.5, WARMS = 0.15;

    /** No reading is believed to be off by more than so many times the usual. */
    private static final double ODD = 2.5;

    /** How odd the readings have to be together before a game piece is the only explanation, and how much one of them counts at most. */
    private static final double LIMIT = 16, ONCE = 10;

    /** The share of its speed that a game piece usually takes away, or that something else adds. */
    private static final double LOSES = 0.1, GAINS = 0.05;

    /** Volts that are too few to do anything. In the model of the motor, none at all would brake it. */
    private static final double NOTHING = 1e-9;

    private static final int HISTORY = 64, PLACE = 0, SPEED = 1, LOADED = 2, LIGHT = 3;

    private final MotorModel motor;
    private boolean measured; // the weight and the delay in the model, not guessed
    private double guess; // the weight at first
    private double at, readAt; // up to when it has followed the model, and when it took the last reading

    // How far off the place, the speed, the load and the lightness may be: their variances, and what they have in common.
    private final double[][] wrong = new double[4][4], next = new double[4][4];
    private final double[][] grows = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}}; // what an error becomes until the next reading

    private double oddness, side; // of the last readings together, and on which side of the model they are
    private double fittedAt, oddAt, loadThen, weightThen; // the last reading that did fit, the first one that did not, and what was known then

    private final double[] sentAt = new double[HISTORY], sentVolts = new double[HISTORY];
    private int sent;
    private double steps; // changes of the volts that have reached the motor on the way, squared
    private boolean coasts; // since the last of them

    /** Volts that it needs more than the model says, such as for cold bearings. */
    double load;

    /** When something has changed its speed that was not the motor. */
    double changed = -1e9;

    /** @param model with places in turns times 60, so that speeds are in RPM. Its weight gets better on the way. */
    WheelObserver(MotorModel model) {
        motor = model;
    }

    /**
     * Begins with a new model, and a wheel that stands still.
     *
     * @param isMeasured false if the weight and the delay in it are only guessed
     */
    void begin(double time, double place, boolean isMeasured) {
        measured = isMeasured;
        guess = motor.kA;
        load = 0;
        for (double[] row : wrong) Arrays.fill(row, 0);
        wrong[LOADED][LOADED] = LOAD * LOAD;
        wrong[LIGHT][LIGHT] = Math.pow(measured ? WEIGHT : GUESSED_WEIGHT, 2);
        standsAt(time, place);
    }

    /** It stands still here. */
    void standsAt(double time, double place) {
        at = time;
        motor.position = place;
        motor.speed = 0;
        for (int i = 0; i < 4; i++) wrong[i][PLACE] = wrong[PLACE][i] = wrong[i][SPEED] = wrong[SPEED][i] = 0;
        fits();
    }

    /** Nobody could read the encoder for a while. Now it is here and about this fast. What is known about its weight and its bearings is still true. */
    void goesOn(double time, double place, double speed, double doubt) {
        standsAt(time, place);
        motor.speed = speed;
        wrong[SPEED][SPEED] = doubt * doubt;
    }

    /** It is here, and about as fast as the model says. The readings before have nothing to do with this one. */
    void isAt(double time, double place) {
        follow(time);
        motor.position = place;
        for (int i = 0; i < 4; i++) wrong[i][PLACE] = wrong[PLACE][i] = 0;
        wrong[SPEED][SPEED] += Math.pow(LOSES * motor.speed, 2);
        fits();
    }

    private void fits() {
        fittedAt = readAt = at;
        oddness = side = 0;
    }

    /** Remembers the volts that the motor got. With none at all, the hub lets go of it. */
    void sent(double time, double volts) {
        double given = volts == 0 ? NOTHING : volts;
        if (sent > 0 && given == sentVolts[(sent - 1) % HISTORY]) return;
        sentAt[sent % HISTORY] = time;
        sentVolts[sent++ % HISTORY] = given;
    }

    /** Goes by the model alone until this moment. */
    void follow(double time) {
        double seconds = time - at, before = motor.speed;
        if (seconds <= 0) return;
        steps = 0;
        move(time);
        // As long as the motor pushes, the volts that it makes by itself let a wrong speed fade away.
        double gained = motor.speed - before, fades = coasts ? 1e-3 : Math.max(1e-3, seconds * motor.kV / motor.kA);
        double stays = Math.exp(-fades), mean = (1 - stays) / fades;
        grows[SPEED][SPEED] = stays;
        grows[PLACE][SPEED] = seconds * mean;
        grows[SPEED][LOADED] = -seconds * mean / motor.kA;
        grows[PLACE][LOADED] = -seconds * seconds * (1 - mean) / fades / motor.kA;
        grows[SPEED][LIGHT] = gained * stays / mean;
        grows[PLACE][LIGHT] = gained * seconds * (mean - stays) / (fades * mean);
        multiply(grows, wrong, next, false);
        multiply(next, grows, wrong, true);
        double off = VOLTS / motor.kA, less = SPEEDING * gained / seconds, late = (measured ? DELAY : GUESSED_DELAY) / motor.kA;
        mayChange(2 * LASTS * (off * off + less * less) * seconds + steps * late * late, seconds, 0);
        wrong[LOADED][LOADED] += WARMS * WARMS * seconds;
    }

    private static void multiply(double[][] a, double[][] b, double[][] to, boolean turned) {
        for (int i = 0; i < 4; i++) {
            for (int j = 0; j < 4; j++) {
                double sum = 0;
                for (int k = 0; k < 4; k++) sum += a[i][k] * (turned ? b[j][k] : b[k][j]);
                to[i][j] = sum;
            }
        }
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
        double missed = place - motor.position, late = LATE * motor.speed, blur = tick * tick / 12 + late * late;
        double usual = wrong[PLACE][PLACE] + blur;
        if (isOdd(missed, missed * missed / usual, before, tick)) {
            double most = (missed * motor.speed < 0 ? LOSES : GAINS) * Math.abs(motor.speed) + 10 * tick;
            mayChange(most * most, at - fittedAt, at - oddAt);
            usual = wrong[PLACE][PLACE] + blur;
            load = loadThen; // the odd readings before this one had nothing to do with these two
            motor.kA = weightThen;
            changed = at;
            fits();
        } else {
            double most = ODD * Math.sqrt(usual);
            missed = Math.max(-most, Math.min(most, missed));
        }
        correct(missed, usual);
    }

    /** Whether something other than the motor must have changed the speed of the wheel. */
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
        System.arraycopy(wrong[PLACE], 0, next[PLACE], 0, 4);
        motor.position += wrong[PLACE][PLACE] / usual * missed;
        motor.speed = Math.max(0, motor.speed + wrong[SPEED][PLACE] / usual * missed); // nothing makes it turn backward
        load = Math.max(-2, Math.min(2, load + wrong[LOADED][PLACE] / usual * missed));
        double lighter = 1 + Math.max(-0.5, Math.min(4, wrong[LIGHT][PLACE] / usual * missed)), most = measured ? 1.5 : 5;
        for (int i = 3; i >= 0; i--) {
            double share = wrong[i][PLACE] / usual;
            for (int j = 0; j < 4; j++) wrong[i][j] -= share * next[PLACE][j];
        }
        motor.kA = Math.max(guess / most, Math.min(guess * most, motor.kA / lighter));
        for (int i = 0; i < 4; i++) {
            wrong[i][LIGHT] /= lighter;
            wrong[LIGHT][i] /= lighter;
        }
        wrong[LIGHT][LIGHT] += Math.pow(UNSURE * (1 - 1 / lighter), 2);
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

    /** Follows the model until this moment, with the volts that reach the motor on the way. */
    private void move(double until) {
        int next = Math.max(0, sent - HISTORY + 1);
        while (next < sent && sentAt[next % HISTORY] + motor.delay <= at) next++;
        while (at < until) {
            double end = next < sent ? Math.min(until, sentAt[next % HISTORY] + motor.delay) : until;
            double volts = next > 0 ? sentVolts[(next - 1) % HISTORY] : NOTHING;
            motor.move(volts, load, end - at);
            if (end < until) {
                double step = sentVolts[next % HISTORY] - volts;
                steps += step * step;
            }
            coasts = volts * motor.speed > 0 && Math.abs(volts) < motor.kV * Math.abs(motor.speed);
            at = end;
            next++;
        }
    }
}
