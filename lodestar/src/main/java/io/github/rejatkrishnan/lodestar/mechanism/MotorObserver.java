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
    private static final double LEARNS = 15; // per second, how fast it learns what the model does not know

    private final double[] sentAt = new double[HISTORY], sentVolts = new double[HISTORY], sentHold = new double[HISTORY];
    private int sent;
    private final MotorModel model;
    private double at;
    private WeightFinder weight; // null when the weight in the model has been measured
    private double faster; // what the model said last about how the speed changes
    private double pushed; // the volts that went into that since the last reading

    /** Where it will be, and how fast, at the moment given to {@link #lookAhead}. */
    double soon, soonSpeed;

    /** Volts that something else pushes it up with, or down if they are negative: a load, another robot, or an obstacle. And the most it believes. */
    double unknown, most;

    /** Where it would be by now, and how fast, if it had gone on without its encoder since the last tick. And the load then, like {@link #unknown}. */
    double unseen, unseenSpeed, usual;

    /** It cannot be anywhere else. */
    double lowest = -Double.MAX_VALUE, highest = Double.MAX_VALUE;

    private double unseenAt, counted; // up to when it has followed that, and what the encoder said at its last tick

    MotorObserver(MotorModel motor) {
        model = motor;
    }

    /** The weight in the model is only a guess, so it looks for the right one, and puts that into the model. */
    void findWeight() {
        weight = new WeightFinder(model.kA);
        weight.begin(at, model.position);
    }

    /** The weight in the model has been measured. */
    void knowsWeight() {
        weight = null;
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
        at = time;
        model.position = soon = position;
        model.speed = soonSpeed = unknown = 0;
        if (weight != null) weight.begin(time, position);
        hasCounted(position);
    }

    /** Nobody could read its encoder for a while. Now it is here and moves this fast. */
    void goesOn(double time, double position, double speed) {
        reset(time, position);
        model.speed = soonSpeed = unseenSpeed = speed;
    }

    /** Its hub has switched the motor off, so nothing drives or brakes it until the next volts get there. */
    void isLetGo() {
        double nothing = 1e-9 * Math.signum(model.speed); // none at all would brake it
        sent(at - model.delay, nothing, sent > 0 ? sentHold[(sent - 1) % HISTORY] : 0);
    }

    private void hasCounted(double measured) {
        counted = measured;
        unseen = model.position;
        unseenSpeed = model.speed;
        unseenAt = at;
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

    /** How far it should have moved since the last tick. */
    double missing() {
        return Math.abs(unseen - counted);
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

    private void goOnUnseen(double time) {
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
    }

    /**
     * Takes a new reading of the encoder.
     *
     * @param tick how far it moves for one tick
     * @param learns false if it should not learn anything about {@link #unknown} from it
     */
    void read(double time, double measured, double tick, boolean learns) {
        double dt = time - at;
        if (dt < 0) return;
        double before = model.speed;
        move(time, weight);
        pushed = dt > 0 ? model.kA * (model.speed - before) / dt : 0;
        double missed = measured - model.position;
        if (Math.abs(missed) > TOO_FAST / model.kV * Math.max(dt, 0.005)) { // no motor does that, so the encoder has jumped
            reset(time, measured);
            return;
        }
        if (weight != null) {
            weight.isAt(measured, time);
            // What has been taken for something unknown so far was in part a wrong weight.
            unknown += (weight.weight() - model.kA) * faster;
            model.kA = weight.weight();
        }
        double share = 1 - Math.exp(-2 * QUICKNESS * dt);
        model.position += share * missed;
        double faster = Math.min(QUICKNESS / 2 * share, 1 / dt) * missed; // it has been wrong since the last reading at most
        model.speed += faster;
        if (learns) unknown = Math.max(-most, Math.min(most, unknown + LEARNS * model.kA * faster));
        if (Math.abs(measured - counted) > 1.5 * tick) hasCounted(measured); // a loose cable can bring a single tick now and then
        else goOnUnseen(time);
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
            double seconds = end - at, before = model.speed;
            if (next > 0) model.move(sentVolts[last], sentHold[last] - unknown, seconds);
            else model.move(0, 0, seconds);
            if (feels != null && seconds > 0) {
                faster = (model.speed - before) / seconds;
                feels.push(model.kA * faster - unknown, seconds);
            }
            at = end;
            next++;
        }
    }
}
