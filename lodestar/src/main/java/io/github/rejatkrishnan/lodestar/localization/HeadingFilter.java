package io.github.rejatkrishnan.lodestar.localization;

/**
 * Keeps the heading of three odometry wheels right, with the hub's gyro as a second opinion.
 *
 * <p>Three wheels tell the heading on every loop, and exactly while the robot stands still. But a wheel slips a tiny
 * bit while it rolls. When the left and the right one differ by a hundredth of an inch, that looks like a turn, and
 * such turns add up. A gyro does not mind slipping wheels, but it creeps, and asking it takes time.
 *
 * <p>So the wheels do the work, and ten times a second the gyro says what it thinks. A Kalman filter weighs the two.
 * It keeps three numbers, and how sure it is of each: what the wheels have counted too much, what the gyro has, and
 * how quickly the gyro creeps. A robot that drives shows what its wheels get wrong, and one that stands still shows
 * what its gyro gets wrong.
 *
 * <p>A wheel can also jam, or lose the floor in a crash. That looks like a turn that starts in an instant, which no
 * robot can do. The wheels are then doubted and the gyro is asked on every loop, until both wheels have rolled a bit
 * and turned just like the gyro.
 */
final class HeadingFilter {
    private static final double DEGREE = Math.PI / 180;

    /**
     * Seconds from one question to the next, how long the gyro may say nothing before it counts as restarted, and how
     * long it may give the same answer while the wheels turn.
     */
    private static final double INTERVAL = 0.1, SILENCE = 0.5, FROZEN = 0.25;

    /** What a wheel slips, in inches per square root of an inch rolled, and the error of a turn, for each radian. */
    private static final double SLIP = 0.006, TURN = 0.003;

    /** How exact the gyro's answer is, and how old it may be, in seconds. */
    private static final double NOISE = 0.05 * DEGREE, LATE = 0.015;

    /** How much a gyro creeps in a second, how much that changes in a second, and how much it wanders on top. */
    private static final double CREEP = 0.05 * DEGREE, CHANGE = 0.002 * DEGREE, WANDER = 0.01 * DEGREE;

    /** No robot starts to turn more suddenly than this, in radians per second squared. */
    private static final double SUDDEN = 60;

    /** No robot turns faster than this, in radians per second. */
    private static final double FASTEST = 15;

    /** Up to how many times the expected error an answer fits, and from how many on something must be wrong. */
    private static final double FITS = 1.5, ODD = 4;

    /** Inches that a doubted wheel has to roll without a mistake, and that the other one rolls before it has failed. */
    private static final double TRUSTED_AFTER = 2, FAILED_AFTER = 6;

    // What the wheels and the gyro have counted too much, how quickly the gyro creeps, and how unsure all that is.
    private double wheels, gyro, creep;
    private double ww, wg, wc, gg, gc, cc = CREEP * CREEP;

    private double slipped, turned, madeUp; // what the wheels did since the gyro was asked
    private double left, right, width; // how far they rolled since the last answer that fits, and how far apart they are

    /**
     * How quickly the robot turns as the wheels say, and how wrong that is at times for a single loop. Nobody knows
     * exactly when the wheels were read, and that matters most when the loops are short.
     */
    private double turnRate, noise;

    /** How quickly it turned when both last agreed. While the wheels are doubted, that is all there is to go by. */
    private double steadyRate;
    private double gyroRate; // the same as the gyro said it at its last two answers
    private boolean doubted, mistaken, certain;
    private double doubtedAt;
    private double goneLeft, goneRight, shouldLeft, shouldRight; // inches since the wheels started to turn unlike the gyro
    private int wrongSide, mistakes;

    private double askedAt = Double.NaN, answeredAt;
    private double agreedAt = Double.NaN, agreedWheels, agreedGyro;
    private double oddAt = Double.NaN, oddGyro, oddBy; // the last answer that did not fit at all
    private double answer = Double.NaN, answerSince, wheelsThen; // the last new answer, and what the wheels said to that
    private boolean lost = true, askNow, fits;
    private double off = Double.NaN;

    /** Counts what the wheels did in one loop: how far the left and the right one rolled, and what turn that makes. */
    void roll(double now, double dt, double left, double right, double turn, double width) {
        slipped += SLIP * SLIP * (Math.abs(left) + Math.abs(right)) / (width * width);
        turned += Math.abs(turn);
        double rate = turn / dt;
        noise = 0.1 + (0.002 + 0.002 * Math.abs(turnRate)) / dt;
        if (!lost && !doubted && oddBy == 0 && Math.abs(rate - turnRate) > SUDDEN * dt + noise) doubt(now, turnRate);
        this.left += left;
        this.right += right;
        this.width = width;
        turnRate = rate;
        if (doubted) {
            madeUp += (rate - steadyRate) * dt;
            askNow = true;
        }
    }

    private void doubt(double now, double rate) {
        doubted = true;
        doubtedAt = now;
        steadyRate = rate;
        mistaken = certain = false;
    }

    /** The wheels have not counted for so many seconds. So the gyro knows better how far the robot has turned, whatever it says. */
    void wheelsMissed(double seconds) {
        double most = Math.max(1, FASTEST * seconds);
        slipped += most * most;
    }

    /** What the wheels say from now on has nothing to do with what they said before. */
    void restart() {
        lost = true;
        doubted = false;
    }

    /** True when the gyro should be asked in this loop. */
    boolean isDue(double now) {
        return askNow || !(now - askedAt < INTERVAL);
    }

    /** What the wheels make up right now because one of them does not roll, in radians per second. */
    double madeUpRate() {
        return doubted ? turnRate - steadyRate : 0;
    }

    /** Which wheel does not roll as it should: -1 for the left one, 1 for the right one, 0 if that is not known. */
    int wrongSide() {
        return wrongSide;
    }

    /** The same, but only once that wheel has missed so much that somebody has to look at it. */
    int failedSide() {
        if (!doubted || !mistaken) return 0;
        boolean isLeft = wrongSide < 0;
        double other = isLeft ? goneRight : goneLeft;
        double gone = isLeft ? goneLeft : goneRight, should = isLeft ? shouldLeft : shouldRight;
        return other > FAILED_AFTER && gone < 0.3 * should ? wrongSide : 0;
    }

    /** How many times the wheels have started to turn unlike the gyro. */
    int mistakes() {
        return mistakes;
    }

    /**
     * What the wheels had counted too much at the last answer, on top of what was known before, if the gyro is right. NaN
     * if there was no answer, or one so odd that the gyro has to say it again.
     */
    double off() {
        return off;
    }

    /** Whether the last answer fits what the wheels say. If not, a wheel may just have begun to go wrong. */
    boolean fits() {
        return fits;
    }

    /**
     * Compares the two.
     *
     * @param wheelsSay the heading in radians as the wheels count it
     * @param gyroSays the same from the gyro, or NaN if it did not answer
     * @return what the wheels have counted too much since the beginning
     */
    double ask(double now, double wheelsSay, double gyroSays) {
        double dt = Double.isNaN(askedAt) ? 0 : now - askedAt, scale = TURN * turned;
        ww += slipped + scale * scale + madeUp * madeUp;
        wg += dt * wc;
        gg += dt * (2 * gc + dt * cc) + WANDER * WANDER * dt;
        gc += dt * cc;
        cc += CHANGE * CHANGE * dt;
        gyro += creep * dt;
        askedAt = now;
        slipped = turned = madeUp = 0;
        askNow = false;
        off = Double.NaN;
        if (Double.isNaN(gyroSays)) {
            if (now - answeredAt > SILENCE) restart();
            return wheels;
        }
        answeredAt = now;
        if (gyroSays != answer) {
            answer = gyroSays;
            answerSince = now;
            wheelsThen = wheelsSay;
        } else if (Math.abs(wheelsSay - wheelsThen) > 0.2 * DEGREE) {
            // This may be chance for a moment. A gyro that gives the same answer all through a turn is as good as none.
            if (now - answerSince > FROZEN) restart();
            else askNow = true;
            return wheels;
        }
        double late = LATE * (doubted ? steadyRate / 2 : turnRate), unsure = NOISE * NOISE + late * late;
        double apart = wheelsSay - gyroSays, turn = gyroSays - agreedGyro, time = now - agreedAt;
        if (lost) {
            follow(apart, unsure);
        } else {
            double surprise = apart - (wheels - gyro), sum = ww - 2 * wg + gg + unsure;
            fits = surprise * surprise < FITS * FITS * sum;
            if (surprise * surprise > ODD * ODD * sum) {
                // Is it still true one loop later?
                boolean again = oddBy * surprise > 0 && Math.abs(surprise) > 0.5 * Math.abs(oddBy);
                double rate = (gyroSays - oddGyro) / (now - oddAt);
                oddAt = now;
                oddGyro = gyroSays;
                oddBy = surprise;
                askNow = true;
                if (!again) return wheels;
                // A wheel may have been wrong for a while before anybody noticed. Then the gyro knows better how quickly
                // the robot turned.
                double byWheels = wheelsSay - agreedWheels;
                if (gyroRestarted((steadyRate + rate) / 2 * time, byWheels, gyroSays, time)
                        && gyroRestarted((gyroRate + rate) / 2 * time, byWheels, gyroSays, time)) {
                    follow(apart, unsure);
                    doubted = false;
                } else {
                    off = surprise;
                    gyroRate = turn / time;
                    learn(surprise, sum, surprise * surprise);
                    if (doubted && !mistaken) countAgain();
                    doubt(now, rate);
                    mistaken = certain = true;
                    mistakes++;
                    findWrongSide(turn);
                }
            } else {
                off = surprise;
                gyroRate = turn / time;
                learn(surprise, sum, 0);
                boolean known = !doubted || agreedAt >= doubtedAt; // how quickly the robot turns now
                if (known) steadyRate = gyroRate;
                if (doubted) watchWheels(known, turn);
                else if (fits) countAgain();
                else findWrongSide(turn);
            }
        }
        oddBy = 0;
        agreedAt = now;
        agreedWheels = wheelsSay;
        agreedGyro = gyroSays;
        left = right = 0;
        if (!doubted) wrongSide = 0;
        return wheels;
    }

    /** While the wheels are doubted: do they turn like the gyro again, and if not, which one is wrong? */
    private void watchWheels(boolean known, double turn) {
        boolean wrong = Math.abs(turnRate - steadyRate) > noise;
        if (wrong != mistaken) startOver(wrong);
        findWrongSide(turn);
        if (!known) return;
        if (mistaken) certain = true;
        else if (!certain || Math.min(goneLeft, goneRight) > TRUSTED_AFTER) doubted = false;
    }

    private void startOver(boolean wrong) {
        mistaken = wrong;
        if (wrong) mistakes++;
        countAgain();
    }

    private void countAgain() {
        goneLeft = goneRight = shouldLeft = shouldRight = 0;
    }

    /** A wheel that stands still or slips has not rolled as far as it should, going by the other one and the gyro. */
    private void findWrongSide(double turn) {
        double l = right - width * turn, r = left + width * turn;
        shouldLeft += Math.abs(l);
        shouldRight += Math.abs(r);
        // No wheel slips so much that it rolls the other way.
        goneLeft += Math.abs(left * l < 0 ? l : left);
        goneRight += Math.abs(right * r < 0 ? r : right);
        if (mistaken) wrongSide = goneLeft * (shouldRight + 0.01) < goneRight * (shouldLeft + 0.01) ? -1 : 1;
    }

    /**
     * Whether the gyro is the one that made up a turn since the two last agreed, because it started again from zero.
     *
     * @param turn how far the robot has turned, going by how quickly it turned before and after
     */
    private boolean gyroRestarted(double turn, double byWheels, double gyroSays, double seconds) {
        double byGyro = gyroSays - agreedGyro;
        if (Math.abs(byGyro) > FASTEST * seconds) return true;
        if (Math.abs(byGyro - byWheels) < 5 * DEGREE || Math.abs(byGyro - turn) < Math.abs(byWheels - turn)) return false;
        // Since it started again, it has only counted what the robot turned after that.
        double middle = byWheels / 2, room = 0.3 * DEGREE + LATE * Math.abs(turnRate);
        return Math.abs(Math.IEEEremainder(gyroSays - middle, 2 * Math.PI)) < Math.abs(middle) + room;
    }

    /** @param slip how much further off the wheels may be than was thought */
    private void learn(double surprise, double sum, double slip) {
        ww += slip;
        sum += slip;
        double w = ww - wg, g = wg - gg, c = wc - gc;
        double byWheels = w / sum, byGyro = g / sum, byCreep = c / sum;
        wheels += byWheels * surprise;
        gyro += byGyro * surprise;
        creep += byCreep * surprise;
        ww -= byWheels * w;
        wg -= byWheels * g;
        wc -= byWheels * c;
        gg -= byGyro * g;
        gc -= byGyro * c;
        cc -= byCreep * c;
    }

    /** Believes the wheels, and takes the gyro from here on. */
    private void follow(double apart, double unsure) {
        gyro = wheels - apart;
        wg = ww;
        gg = ww + unsure;
        gc = wc;
        lost = false;
        fits = true;
        off = 0;
        steadyRate = gyroRate = turnRate;
    }
}
