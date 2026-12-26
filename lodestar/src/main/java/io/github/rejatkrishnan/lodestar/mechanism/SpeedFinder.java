package io.github.rejatkrishnan.lodestar.mechanism;

/**
 * Finds out how fast a motor can move its mechanism, and how heavy that is, from its first push.
 *
 * <p>The type of a motor says how fast it turns, but only for the encoder that sits on the motor itself. One on the shaft of an arm or on
 * the spool of a lift may count fifty times faster.
 *
 * <p>So this compares the mechanism with imaginary ones that get the same volts. They differ in how long they take to get going, in how many
 * volts something holds them back with, and in how late new volts reach their motor. Each of them says how many times faster the real one is,
 * and those that move most like it count most. As long as the type of the motor explains what the encoder says, that is right.
 */
final class SpeedFinder {
    /** Seconds that the imaginary ones take to get going, the volts that hold them back, and the seconds until new volts reach them. */
    private static final double[] SETTLING = {0.035, 0.053, 0.08, 0.12, 0.18, 0.27, 0.41, 0.62}, HELD = {0.1, 0.5, 1, 1.7, 2.6, 4};
    private static final double[] LATE = {0.012, 0.026};

    /** What is usual, and by how many times or volts that varies. */
    private static final double USUAL = 0.11, VARIES = 0.65, HOLDS = 0.8, KNOWN = 0.9, UNKNOWN = 2;

    /** How well the type of a motor is known, and how many times faster another encoder may count. Both as logarithms. */
    private static final double TYPE = 0.1, FINER = 1, FINER_VARIES = 1.5;

    /** How likely another encoder is before it has moved, how unlikely the motor's own has to be before it stops looking, and before that is clear. */
    private static final double OTHER = 0.2, SURE = 0.02, UNCLEAR = 0.15;

    private static final double MISFITS = 0.1, OFF = 0.004; // the share by which an imaginary one is off, and the seconds
    private static final double EARLY = 0.5; // the share before it has moved
    private static final double FIRST = 2.5, RAMP = 40; // volts, and volts more per second, that push it until it moves
    private static final double ENOUGH = 1; // volts of a push that says something
    private static final double PATIENCE = 0.17, UNKNOWN_PATIENCE = 0.25; // seconds that a push may take to move it, also if nobody knows its weight
    private static final double STOPPED = 0.05; // seconds without a tick, besides four times as many as usual
    private static final double CALMS_DOWN = 0.4; // seconds, when something has moved it before
    private static final double CALM = 40; // ticks per second
    private static final double SHORT = 0.25, LONG = 0.6; // seconds after which there is nothing more to learn

    private static final int HISTORY = 64, MANY = SETTLING.length * HELD.length * LATE.length, GROUP = SETTLING.length * HELD.length;

    private final double type; // the logarithm of what the motor's type says
    private final double finer, finerVaries; // how many times faster another encoder counts, see FINER
    private final double patience;
    private final MotorModel[] imagined = new MotorModel[MANY]; // first those with the shortest delay
    private final double[] usual = new double[MANY]; // how unusual each of them is
    private final double[] share = new double[MANY]; // of all mechanisms that are like it

    // What the readings say about how many times faster the real one is than each of them. As logarithms: how sure that is, the sum, and the squares.
    private final double[] sure = new double[MANY], sum = new double[MANY], squares = new double[MANY];
    private final double[] still = new double[MANY]; // how far each of them was when the real one had not moved yet, as a logarithm

    private final double[] sentAt = new double[HISTORY], sentVolts = new double[HISTORY], sentHold = new double[HISTORY];
    private int sent, first; // the first one of this push

    private double at, last; // the last reading
    private double seenAt, seen, olderAt, older; // two of the readings before that
    private boolean pushes, moves;
    private boolean inVain; // nothing has moved it
    private double way, room; // where this push goes, and how far it may move before this has to know something
    private double since, begunAt, from, drifts; // when and where it began, from where it goes with the push, and how fast it moved before
    private double movedSince, volts;
    private double counted, countedAt; // the last tick
    private double calmAt = Double.NaN; // when it should be calm at last

    private final double before; // how likely another encoder was before this push
    private double kV, kA, speed, held, doubt, doubtsWeight, other; // what it says
    private boolean decided, another, knows;

    /**
     * @param typeSays the volts for one unit per second, as the type of the motor says
     * @param gravityKnown whether somebody has said how heavy it is
     * @param surelyAnother true if somebody wants it to move faster than the motor could with its own encoder. Then the volts are those for a
     *     motor that just reaches that speed
     */
    SpeedFinder(double typeSays, boolean gravityKnown, boolean surelyAnother) {
        before = surelyAnother ? 1 : OTHER;
        finer = surelyAnother ? 0.5 : FINER;
        finerVaries = surelyAnother ? 0.7 : FINER_VARIES;
        kV = typeSays;
        kA = USUAL * typeSays;
        type = -Math.log(typeSays);
        patience = gravityKnown ? PATIENCE : UNKNOWN_PATIENCE;
        double all = 0;
        for (int i = 0; i < MANY; i++) {
            MotorModel one = imagined[i] = new MotorModel();
            one.kA = SETTLING[i % GROUP / HELD.length];
            one.kS = HELD[i % HELD.length];
            one.loss = 0.1;
            one.delay = LATE[i / GROUP];
            usual[i] = square(Math.log(one.kA / USUAL) / VARIES) + square((one.kS - HOLDS) / (gravityKnown ? KNOWN : UNKNOWN));
            all += share[i] = Math.exp(-usual[i] / 2);
        }
        for (int i = 0; i < MANY; i++) share[i] /= all;
    }

    /** It is here, and moves this fast. */
    void begin(double time, double position, double speed) {
        at = seenAt = time;
        olderAt = time - 0.05;
        last = seen = position;
        older = position - 0.05 * speed;
        pushes = moves = false;
    }

    /** The volts that its motor should make by itself by now, because it turns that fast. The sign says which way it moves then. */
    double shouldMake() {
        double sum = 0;
        for (int i = 0; i < MANY; i++) sum += share[i] * imagined[i].speed;
        return pushes ? sum : 0;
    }

    /** How much further its motor's own encoder should have counted by now. */
    double misses() {
        if (!pushes) return 0;
        double sum = 0;
        for (int i = 0; i < MANY; i++) sum += share[i] * imagined[i].position;
        return way * Math.max(0, Math.abs(sum) * Math.exp(type) - Math.abs(last - begunAt));
    }

    /** How fast it has moved lately, in units per second. */
    double drift() {
        return at > olderAt ? (last - older) / (at - olderAt) : 0;
    }

    private void isHere(double time, double position) {
        at = time;
        last = position;
        if (time - seenAt < 0.05) return;
        olderAt = seenAt;
        older = seen;
        seenAt = time;
        seen = position;
    }

    /** False while something from before moves it, so that a push would not say much. Nobody waits long for that. */
    boolean isCalm(double time, double tick) {
        if (Double.isNaN(calmAt)) calmAt = time + CALMS_DOWN;
        return at - olderAt > 0.049 && Math.abs(drift()) < CALM * tick && !isPushed(time) || time > calmAt;
    }

    /** Whether its motor still gets the volts of an older push, because new ones take a moment to reach it. */
    private boolean isPushed(double time) {
        for (int i = sent - 1; i >= Math.max(0, sent - HISTORY + 1); i--) {
            if (Math.abs(sentVolts[i % HISTORY] - sentHold[i % HISTORY]) > ENOUGH) return true;
            if (sentAt[i % HISTORY] < time - LATE[LATE.length - 1]) return false;
        }
        return false;
    }

    /** What it could not get past may be no problem for the next push. */
    void triesAgain() {
        inVain = false;
    }

    /** True as long as no push has shown anything. */
    boolean knowsNothing() {
        return !decided;
    }

    /** A push begins now. It should have moved this far at most when somebody needs to know something. */
    void begins(double newWay, double newRoom) {
        way = newWay;
        room = newRoom;
        pushes = true;
        moves = false;
        first = sent;
        calmAt = Double.NaN;
        since = at;
        from = begunAt = last;
        drifts = way * drift() > 0 ? drift() : 0;
        for (int i = 0; i < MANY; i++) sure[i] = sum[i] = squares[i] = 0;
        rest();
    }

    /** The imaginary ones stand still. */
    private void rest() {
        for (int i = 0; i < MANY; i++) imagined[i].position = imagined[i].speed = still[i] = 0;
    }

    /** The volts that show best what it is like. They grow until it moves, and stay the same from then on. */
    double firstPush(double time) {
        if (!moves) volts = Math.min(12, FIRST + RAMP * (time - since));
        return way * volts;
    }

    /** These volts have been sent to the motor. The part that holds it against gravity, as far as that is known, is one of them. */
    void sent(double time, double given, double hold) {
        sentAt[sent % HISTORY] = time;
        sentVolts[sent % HISTORY] = given;
        sentHold[sent++ % HISTORY] = hold;
        if (!moves && Math.abs(given - hold) < ENOUGH) pushes = false; // nobody wants to move it any more
    }

    /** Moves the imaginary ones on. */
    private void push(double until) {
        for (int group = 0; group < LATE.length; group++) {
            double now = at;
            int next = Math.max(0, sent - HISTORY + 1);
            while (next < sent && sentAt[next % HISTORY] + LATE[group] <= now) next++;
            while (now < until) {
                double end = next < sent ? Math.min(until, sentAt[next % HISTORY] + LATE[group]) : until;
                int one = (next - 1) % HISTORY;
                if (next > first) for (int i = group * GROUP; i < (group + 1) * GROUP; i++) imagined[i].move(sentVolts[one], sentHold[one], end - now);
                now = end;
                next++;
            }
        }
    }

    /** The volts that push it at this moment. */
    private double pushing(double time) {
        for (int i = sent - 1; i >= Math.max(0, sent - HISTORY + 1); i--) {
            if (i < first) return Double.MAX_VALUE; // it has not got there yet
            if (sentAt[i % HISTORY] + LATE[LATE.length / 2] <= time) return way * (sentVolts[i % HISTORY] - sentHold[i % HISTORY]);
        }
        return 0;
    }

    /**
     * The encoder said that it was here.
     *
     * @return true if it knows something new now
     */
    boolean isAt(double position, double time, double tick) {
        double dt = time - at;
        if (dt <= 0) return false;
        if (pushes) push(time);
        isHere(time, position);
        if (inVain && Math.abs(position - from) > 2.5 * tick) { // what has blocked it lets go now
            inVain = false;
            seenAt = olderAt = time;
            seen = older = position;
        }
        if (!pushes) return false;
        double moved = way * (position - from - drifts * (time - since));
        if (!moves && Math.abs(moved) > 1.5 * tick && time - since < LATE[0]) { // it moves by itself, or somebody moves it
            begins(way, room);
            return false;
        }
        if (!moves) {
            if (way * (position - from) < -0.5 * tick) { // the push is still too weak to stop it, so for those that only feel the push it begins now
                from = position;
                rest();
            }
            if (moved < 1.5 * tick) {
                for (int i = 0; i < MANY; i++) still[i] = way * imagined[i].position;
                if (time - since > patience) {
                    pushes = false;
                    inVain = true;
                }
                return false;
            }
            moves = true;
            movedSince = countedAt = time - dt;
            counted = from;
            for (int i = 0; i < MANY; i++) still[i] = Math.log(Math.max(1e-9, still[i]) / (1.5 * tick));
        }
        double lasts = time - movedSince;
        boolean news = moved > 0.5 * tick && Math.abs(position - counted) > 0.5 * tick;
        if (time - since > 0.06 && pushing(time) < ENOUGH || !news && hasStopped(time, tick)) { // the push is over
            pushes = false;
            another = other > 0.5;
            says();
            knows = decided = true;
            return true;
        }
        if (news) {
            double off = Math.hypot(Math.hypot(MISFITS, 2 * OFF / lasts), 0.4 * tick / moved), counts = (time - countedAt) / lasts / (off * off);
            counted = position;
            countedAt = time;
            for (int i = 0; i < MANY; i++) {
                double times = Math.log(moved / Math.max(way * imagined[i].position, 0.25 * OFF * OFF / imagined[i].kA));
                sure[i] += counts;
                sum[i] += counts * times;
                squares[i] += counts * times * times;
            }
            conclude();
        }
        if (moved > room || lasts > (other < UNCLEAR ? 0.1 : 0.25) || lasts > 0.05 && moved > 8 * tick && other > 1 - SURE) decided = true;
        if (lasts > LONG || lasts > SHORT && other < 0.1) knows = true;
        return news;
    }

    /** The next tick should have come long ago, so something is in its way. */
    private boolean hasStopped(double time, double tick) {
        double ticks = way * (counted - from) / tick;
        return time - countedAt > STOPPED + 4 * (countedAt - movedSince) / Math.max(1, ticks);
    }

    /** How badly it fits when it is expected that the real one is so many times faster, give or take. */
    private double misfit(int i, double expected, double giveOrTake) {
        double sureBefore = 1 / square(giveOrTake), all = sure[i] + sureBefore, mean = (sum[i] + sureBefore * expected) / all;
        return squares[i] + sureBefore * expected * expected - all * mean * mean + Math.log(all / sureBefore) + usual[i]
                + square(Math.max(0, mean + still[i]) / EARLY); // the real one had not moved yet
    }

    private static double square(double x) {
        return x * x;
    }

    /** Which explanation is better: the motor's own encoder, or another one? */
    private void conclude() {
        double own = explain(type, TYPE), some = explain(type + finer, finerVaries);
        double best = Math.min(own, some);
        own = (1 - before) * Math.exp((best - own) / 2);
        some = before * Math.exp((best - some) / 2);
        other = some / (own + some);
        if (!decided || Math.abs(other - (another ? 0 : 1)) < 0.1) another = other > 0.5;
        says();
    }

    /** What the better explanation says about the mechanism. */
    private void says() {
        if (another) explain(type + finer, finerVaries);
        else explain(type, TYPE);
    }

    /** @return how badly that explains it */
    private double explain(double expected, double giveOrTake) {
        double best = Double.MAX_VALUE, sureBefore = 1 / square(giveOrTake);
        for (int i = 0; i < MANY; i++) best = Math.min(best, misfit(i, expected, giveOrTake));
        double all = 0, v = 0, vv = 0, a = 0, aa = 0, fast = 0, load = 0;
        for (int i = 0; i < MANY; i++) {
            double w = Math.exp((best - misfit(i, expected, giveOrTake)) / 2), says = (sum[i] + sureBefore * expected) / (sure[i] + sureBefore);
            double heavy = Math.log(imagined[i].kA) - says, unsure = 1 / (sure[i] + sureBefore);
            all += w;
            v -= w * says;
            vv += w * (says * says + unsure);
            a += w * heavy;
            aa += w * (heavy * heavy + unsure);
            fast += w * Math.exp(says) * imagined[i].speed;
            load += w * imagined[i].kS;
        }
        kV = Math.exp(v / all);
        kA = Math.exp(a / all);
        doubt = Math.sqrt(Math.max(0, vv / all - square(v / all)));
        doubtsWeight = Math.sqrt(Math.max(0, aa / all - square(a / all)));
        speed = fast / all + drifts;
        held = load / all;
        return best - 2 * Math.log(all);
    }

    /** True until a push has shown something. */
    boolean feels() {
        return !decided && !inVain;
    }

    /** True while a push is going on that it learns from. */
    boolean pushes() {
        return pushes;
    }

    boolean moves() {
        return moves;
    }

    /** True if the encoder is another one than the motor's own. */
    boolean isAnother() {
        return another;
    }

    /** True when there is nothing more to learn. */
    boolean knows() {
        return knows;
    }

    /** Volts for one unit per second, and for one more in each second. */
    double kV() {
        return another ? kV : Math.exp(-type);
    }

    double kA() {
        return kA;
    }

    /** How fast it is now, in units per second. */
    double speed() {
        return speed;
    }

    /** The volts that hold it back. */
    double held() {
        return held;
    }

    /** The share by which {@link #kV} may still be wrong. */
    double doubt() {
        return doubt;
    }

    /** The share by which {@link #kA} may still be wrong. */
    double doubtsWeight() {
        return doubtsWeight;
    }
}
