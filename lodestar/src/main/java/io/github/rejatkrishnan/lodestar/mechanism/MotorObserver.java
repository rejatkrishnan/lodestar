package io.github.rejatkrishnan.lodestar.mechanism;

/**
 * Knows how fast a mechanism moves right now, and where it will be when the next power reaches the motor.
 *
 * <p>The speed that the hub reports is an average over the last 50 ms, which is too old for quick
 * corrections. So this follows the encoder with the measured motor model instead.
 */
final class MotorObserver {
    private static final int HISTORY = 32;
    private static final double QUICKNESS = 45; // per second, how fast the encoder corrects the model
    private static final double TOO_FAST = 30; // volts for a speed that no mechanism has, not even next to one that runs the other way
    private static final double FASTEST = 12; // volts for the highest speed that a battery can bring
    private static final double LEARNS = 15; // per second, how fast it learns what the model does not know
    private static final double QUICK = 3, TELLS = 0.85; // see overlooked(): at least so many volts, and at most this share of its speed from rest
    private static final double SETTLES = 1; // seconds until a mechanism that does not move any more counts from where its encoder says by then

    /** The share by which the top speed may be wrong that the type of its motor says, and at least the one that its first push has shown. */
    private static final double TYPE = 0.1, SHOWN = 0.15;

    /** The same for the weight and the speed after readings that no motor could explain. */
    private static final double WEIGHT_ANEW = 0.7, SPEED_ANEW = 0.3;

    private final double[] sentAt = new double[HISTORY], sentVolts = new double[HISTORY], sentHold = new double[HISTORY];
    private int sent;
    private final MotorModel model;
    private double at;
    private WeightFinder weight; // null when the weight in the model has been measured
    private SpeedFinder fastest; // null once its first push has shown how fast the motor can move it
    private SpeedContest contest; // looks for a better answer from that push on, until it is settled
    private double typeSays; // what the type of the motor says about that, in volts for one unit per second
    private boolean gravityKnown, surelyAnother; // see findSpeed()
    private double faster; // what the model said last about how the speed changes
    private int jumps; // readings in a row that no motor could explain
    private double jumpedFrom, jumpedAt; // where and when that began
    private double pushed; // the volts that went into that since the last reading

    /** Where it will be, and how fast, at the moment given to {@link #lookAhead}. */
    double soon, soonSpeed;

    /** Volts that something else pushes it up with, or down if they are negative: a load, another robot, or an obstacle. And the most it believes. */
    double unknown, most;

    /** Where it would be by now, and how fast, if it had gone on without its encoder since the last tick. And the load then, like {@link #unknown}. */
    double unseen, unseenSpeed, usual;

    /** Only more ticks than these mean that it moves. A loose cable can bring a single one now and then. */
    double trembles = 1.5;

    /** It cannot be anywhere else. */
    double lowest = -Double.MAX_VALUE, highest = Double.MAX_VALUE;

    private double unseenAt, unseenFrom, unseenFromAt, counted; // up to when it has followed that, from where and when, and what the encoder said then

    /**
     * Its encoder has to miss more than this before anybody asks whether its cable was off. When the motor turns around, its gears have some play, and
     * nothing else moves for a moment. If it was on its way already, this is not so, and less is enough.
     */
    double matters = Double.MAX_VALUE, mattersOnTheWay = Double.MAX_VALUE;

    private double movedThen; // how fast it was at the last tick
    private double stoodUntil, resumedAt = Double.NaN, resumedFrom, wouldBe, wouldMove; // when it counts again after it missed as much
    private double overlooked; // the way that its encoder has surely missed

    MotorObserver(MotorModel motor) {
        model = motor;
    }

    /** The weight in the model is only a guess, so it looks for the right one, and puts that into the model. */
    void findWeight() {
        weight = new WeightFinder(model.kA, model.kV);
        weight.begin(at, model.position);
    }

    /** The weight in the model has been measured. */
    void knowsWeight() {
        weight = null;
    }

    /**
     * Nobody has seen yet how fast the motor can move it. The type of the motor says that, but the encoder may be another one than the
     * motor's own. So the first push shows it, and then it is in the model.
     *
     * @param weightKnown whether somebody has said how heavy it is
     * @param anotherEncoder whether it surely has another encoder, see {@link SpeedFinder}
     */
    void findSpeed(boolean weightKnown, boolean anotherEncoder) {
        typeSays = model.kV;
        gravityKnown = weightKnown;
        surelyAnother = anotherEncoder;
        contest = null;
        fastest = new SpeedFinder(typeSays, gravityKnown, surelyAnother);
        fastest.begin(at, model.position, 0);
    }

    /** The speed in the model is right. */
    void knowsSpeed() {
        fastest = null;
        contest = null;
    }

    /** True as long as nobody knows how fast the motor can move it, so that it needs a {@link #firstPush}. */
    boolean feels() {
        return fastest != null && fastest.feels();
    }

    /** True if nobody has seen it move, so that the speed in the model may be wrong by any factor. */
    boolean isAnyonesGuess() {
        return fastest != null && fastest.knowsNothing();
    }

    /** True while the speed in the model may still change. */
    boolean learnsSpeed() {
        return fastest != null || contest != null;
    }

    /**
     * The volts for the first push, besides those that hold it against gravity. Or NaN while it should come to rest before that.
     *
     * @param way 1 for up, -1 for down
     * @param room how far it may go until then
     * @param pulls the volts that gravity usually takes at this place, if nobody has said that
     */
    double firstPush(double time, double way, double room, double pulls, double tick) {
        if (!fastest.pushes()) {
            if (!fastest.isCalm(time, tick)) return Double.NaN;
            fastest.begins(way, room);
            contest = new SpeedContest(at, model.position, typeSays, gravityKnown, pulls, surelyAnother);
            contest.goesOn(at, model.position, fastest.drift(), tick); // an arm that nobody holds falls until the push gets to its motor
        }
        return fastest.firstPush(time);
    }

    /** What it could not get past may be no problem for the next push. */
    void triesAgain() {
        if (fastest != null) fastest.triesAgain();
    }

    /** The share by which the weight in the model may be wrong. */
    double weightIsOffBy() {
        return weight == null ? 0.08 : weight.isOffBy();
    }

    /** The volts that have changed its speed since the reading before the last one. */
    double pushed() {
        return pushed;
    }

    /** Something keeps it from moving as it should, or has just let go of it. */
    void isHeld() {
        if (weight != null) weight.isHeld();
    }

    /** It is standing still here. */
    void reset(double time, double position) {
        goesOn(time, position, 0, 0);
    }

    private void isHere(double time, double position) {
        at = time;
        model.position = soon = position;
        model.speed = soonSpeed = unknown = 0;
        if (weight != null) weight.begin(time, position);
        hasCounted(position);
    }

    /**
     * Nobody could read its encoder for a while. Now it is here and moves this fast.
     *
     * @param tick how far it moves for one tick, or 0 if it stands still
     */
    void goesOn(double time, double position, double speed, double tick) {
        isHere(time, position);
        if (fastest != null) fastest.begin(time, position, speed);
        if (contest != null) contest.goesOn(time, position, speed, tick);
        model.speed = soonSpeed = unseenSpeed = speed;
    }

    /** Its hub has switched the motor off, so nothing drives or brakes it until the next volts get there. */
    void isLetGo() {
        double nothing = 1e-9 * Math.signum(model.speed); // none at all would brake it
        sent(at - model.delay, nothing, sent > 0 ? sentHold[(sent - 1) % HISTORY] : 0);
    }

    private void hasCounted(double measured) {
        counted = measured;
        unseen = unseenFrom = model.position;
        unseenSpeed = movedThen = model.speed;
        unseenAt = unseenFromAt = at;
    }

    /** The moment for which {@link #position} and {@link #speed} are true. */
    double time() {
        return at;
    }

    double position() {
        return model.position;
    }

    double speed() {
        return model.speed;
    }

    /** Goes on by the model alone, without the encoder. */
    void follow(double time) {
        move(time, null);
        double place = Math.max(lowest, Math.min(highest, model.position));
        if (place != model.position) model.speed = 0;
        model.position = place;
    }

    /**
     * The way that its encoder has missed because its cable was off, or 0. It is only told once.
     *
     * <p>What something has held begins to move from rest. So when an encoder counts again, and right away as fast as the mechanism would be by now if
     * nothing had held it, it has moved all the time.
     */
    double overlooked() {
        double way = overlooked;
        overlooked = 0;
        return way;
    }

    private void seesWhatItMissed(double time, double measured) {
        double seconds = time - resumedAt;
        if (!(seconds > 0.004)) return;
        // Something that gives way pushes it on in the first moment, about as hard as its own motor.
        double fromRest = 2 * (1 - Math.exp(-(seconds / 2 + resumedAt - stoodUntil) * model.kV / model.kA));
        if (fromRest < TELLS && (measured - resumedFrom) / seconds / wouldMove > (1 + fromRest) / 2) {
            overlooked = wouldBe - resumedFrom;
            isHere(time, measured + overlooked);
            model.speed = soonSpeed = unseenSpeed = wouldMove;
        }
        resumedAt = Double.NaN;
    }

    /** How far it should have moved since the last tick. */
    double missing() {
        return Math.abs(unseen - unseenFrom);
    }

    /** The volts that the motor has got at least all the time between these two moments, with their sign, or 0 if they have changed sides. */
    double leastBetween(double from, double to) {
        double up = Double.MAX_VALUE, down = Double.MAX_VALUE;
        for (int i = sent - 1; i >= Math.max(0, sent - HISTORY + 1); i--) {
            if (sentAt[i % HISTORY] < to) {
                up = Math.min(up, sentVolts[i % HISTORY]);
                down = Math.min(down, -sentVolts[i % HISTORY]);
            }
            if (sentAt[i % HISTORY] <= from) return up > 0 ? up : down > 0 ? -down : 0;
        }
        return 0;
    }

    /** The encoder has not counted since its last tick, and the mechanism has moved on. */
    void believeUnseen() {
        at = unseenAt;
        model.position = unseen;
        model.speed = unseenSpeed;
        unknown = usual;
    }

    /** Up to now, its encoder has not counted since its last tick. */
    void goOnUnseen(double time) {
        double nowAt = at, position = model.position, speed = model.speed, load = unknown;
        believeUnseen();
        follow(time);
        unseen = model.position;
        unseenSpeed = model.speed;
        unseenAt = at;
        at = nowAt;
        model.position = position;
        model.speed = speed;
        unknown = load;
    }

    /**
     * Remembers what was sent.
     *
     * @param volts what the motor got
     * @param hold the part of it that holds the mechanism against gravity
     */
    void sent(double time, double volts, double hold) {
        sentAt[sent % HISTORY] = time;
        sentVolts[sent % HISTORY] = volts;
        sentHold[sent++ % HISTORY] = hold;
        if (fastest != null) fastest.sent(time, volts, hold);
        if (contest != null) contest.sent(time, volts, hold);
    }

    /**
     * Takes a new reading of the encoder.
     *
     * @param tick how far it moves for one tick
     * @param learns false if it should not learn anything about {@link #unknown} from it
     */
    void read(double time, double measured, double tick, boolean learns) {
        double dt = time - at;
        if (contest != null) contest.read(time, measured, tick);
        if (dt < 0 || fastest != null && !knowsEnough(time, measured, tick)) return;
        double before = model.speed;
        move(time, weight);
        pushed = dt > 0 ? model.kA * (model.speed - before) / dt : 0;
        double missed = measured - model.position;
        if (Math.abs(missed) > TOO_FAST / model.kV * Math.max(dt, 0.005)) { // no motor does that, so the encoder has jumped
            jumps(time, measured, tick);
            return;
        }
        jumps = 0;
        if (contest != null && (fastest == null || !fastest.feels())) goByTheBest();
        if (weight != null) {
            weight.isAt(measured, time);
            // What has been taken for something unknown so far was in part a wrong weight.
            unknown += (weight.weight() - model.kA) * faster + (weight.slow() - model.kV) * model.speed;
            model.kA = weight.weight();
            model.kV = weight.slow();
        }
        double share = 1 - Math.exp(-2 * QUICKNESS * dt);
        model.position += share * missed;
        double faster = Math.min(QUICKNESS / 2 * share, 1 / dt) * missed; // it has been wrong since the last reading at most
        model.speed += faster;
        if (learns) unknown = Math.max(-most, Math.min(most, unknown + LEARNS * model.kA * faster));
        boolean counts = Math.abs(measured - counted) > trembles * tick;
        if (!Double.isNaN(resumedAt)) seesWhatItMissed(time, measured);
        boolean stood = stoodUntil > unseenFromAt;
        if (!counts || stood) goOnUnseen(time);
        if (!counts) {
            stoodUntil = time;
            counted += Math.min(1, dt / SETTLES) * (measured - counted); // otherwise noise would count as a movement a while later
        } else if (overlooked == 0) {
            if (stood && missing() > (movedThen / unseenSpeed > 0.7 ? mattersOnTheWay : matters) && Math.abs(unseenSpeed) * model.kV > QUICK) {
                resumedAt = time;
                resumedFrom = measured;
                wouldBe = unseen;
                wouldMove = unseenSpeed;
            }
            hasCounted(measured);
        }
    }

    /** The encoder is not where the model said. When it goes on like that, it is the model that is wrong, as long as nobody has measured it. */
    private void jumps(double time, double measured, double tick) {
        if (jumps++ == 0) {
            jumpedFrom = measured;
            jumpedAt = time;
        }
        double fast = time > jumpedAt ? (measured - jumpedFrom) / (time - jumpedAt) : 0;
        isHere(time, measured);
        unseenSpeed = 0;
        if (jumps < 4 || weight == null || Math.abs(fast) * model.kV < FASTEST) return;
        double times = Math.abs(fast) * model.kV / FASTEST; // it is at least so many times faster than anyone thought
        model.kV /= times;
        model.kA /= times;
        weight.isAbout(model.kA, WEIGHT_ANEW, model.kV, SPEED_ANEW);
        model.speed = soonSpeed = unseenSpeed = fast;
        jumps = 0;
    }

    /** Goes by the imaginary mechanism that is most like this one, as soon as that is clear. */
    private void goByTheBest() {
        if (contest.knowsBetter(model.kV)) {
            unknown = Math.max(-most, Math.min(most, unknown + (contest.kV() - model.kV) * model.speed));
            model.kV = contest.kV();
            model.kA = contest.kA();
            if (weight != null) weight.isAbout(model.kA, contest.doubtsWeight(), model.kV, contest.doubt());
            fastest = null;
        }
        if (contest.isSettled()) contest = null;
    }

    /** @return false if only the finder can say anything so far */
    private boolean knowsEnough(double time, double measured, double tick) {
        boolean knew = !fastest.feels(), news = fastest.isAt(measured, time, tick);
        if (fastest.feels()) knew = false; // what has blocked it lets go now, so it needs another push
        if (!knew) {
            isHere(time, measured);
            model.speed = soonSpeed = unseenSpeed = fastest.moves() ? fastest.speed() : 0;
            if (!fastest.moves()) {
                unseen = measured + fastest.misses();
                unseenSpeed = fastest.shouldMake() / model.kV;
            }
        }
        if (news && !fastest.feels()) {
            double before = model.kV, held = -Math.signum(model.speed) * (fastest.held() - model.kS);
            model.kV = fastest.kV();
            model.kA = fastest.kA();
            double doubt = fastest.isAnother() ? Math.max(SHOWN, fastest.doubt()) : TYPE;
            if (weight != null) weight.isAbout(model.kA, fastest.doubtsWeight(), model.kV, doubt);
            unknown = Math.max(-most, Math.min(most, knew ? unknown + (model.kV - before) * model.speed : held));
        }
        if (fastest.knows()) fastest = null;
        return knew;
    }

    void lookAhead(double time) {
        double nowAt = at, position = model.position, speed = model.speed;
        move(time, null);
        soon = model.position;
        soonSpeed = model.speed;
        at = nowAt;
        model.position = position;
        model.speed = speed;
    }

    /**
     * Follows the model until this moment, with the volts that reach the motor on the way.
     *
     * @param feels who wants to know how hard it was pushed, or null
     */
    private void move(double until, WeightFinder feels) {
        int next = Math.max(0, sent - HISTORY + 1);
        while (next < sent && sentAt[next % HISTORY] + model.delay <= at) next++;
        while (at < until) {
            double end = next < sent ? Math.min(until, sentAt[next % HISTORY] + model.delay) : until;
            int last = (next - 1) % HISTORY;
            double seconds = end - at, before = model.speed, place = model.position;
            if (next > 0) model.move(sentVolts[last], sentHold[last] - unknown, seconds);
            else model.move(0, 0, seconds);
            if (feels != null && seconds > 0) {
                faster = (model.speed - before) / seconds;
                double given = next > 0 ? sentVolts[last] : 0, spins = (model.position - place) / seconds;
                spins *= given * spins < 0 ? 1 + model.loss : Math.abs(given) < model.kV * Math.abs(spins) ? 0 : 1 - model.loss;
                feels.push(model.kA * faster - unknown + model.kV * spins, spins, seconds);
            }
            at = end;
            next++;
        }
    }
}
