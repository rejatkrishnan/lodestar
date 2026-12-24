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

    private final double[] sentAt = new double[HISTORY], sentVolts = new double[HISTORY], sentHold = new double[HISTORY];
    private int sent;
    private double at, position, speed;
    private double kS, kV, kA, delay;

    /** Where it will be, and how fast, at the moment given to {@link #lookAhead}. */
    double soon, soonSpeed;

    void useModel(double friction, double perSpeed, double perAcceleration, double secondsToArrive) {
        kS = friction;
        kV = perSpeed;
        kA = perAcceleration;
        delay = secondsToArrive;
    }

    /** It is standing still here. */
    void reset(double time, double newPosition) {
        at = time;
        position = newPosition;
        speed = 0;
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

    /** Takes a new reading of the encoder. */
    void read(double time, double measured) {
        double dt = time - at;
        if (dt <= 0) return;
        move(time);
        double missed = measured - position, share = 1 - Math.exp(-2 * QUICKNESS * dt);
        position += share * missed;
        speed += Math.min(QUICKNESS / 2 * share, 1 / dt) * missed; // it has been wrong since the last reading at most
    }

    void lookAhead(double time) {
        double nowAt = at, nowPosition = position, nowSpeed = speed;
        move(time);
        soon = position;
        soonSpeed = speed;
        at = nowAt;
        position = nowPosition;
        speed = nowSpeed;
    }

    /** Follows the model until this moment, with the volts that reach the motor on the way. */
    private void move(double until) {
        int next = Math.max(0, sent - HISTORY + 1);
        while (next < sent && sentAt[next % HISTORY] + delay <= at) next++;
        while (at < until) {
            double end = next < sent ? Math.min(until, sentAt[next % HISTORY] + delay) : until;
            if (next > 0) push(sentVolts[(next - 1) % HISTORY], sentHold[(next - 1) % HISTORY], end - at);
            else push(0, 0, end - at);
            at = end;
            next++;
        }
    }

    private void push(double given, double hold, double dt) {
        if (given * speed > 0 && Math.abs(given) < kV * Math.abs(speed)) dt = coast(given, hold, dt);
        push(given - hold, dt);
    }

    /**
     * With less power than the motor makes by itself, it coasts: only friction and gravity change its speed.
     *
     * @return the time left when it has become slow enough for the motor to push again
     */
    private double coast(double given, double hold, double dt) {
        double slowing = -(hold + kS * Math.signum(speed)) / kA, end = given / kV;
        double time = slowing * speed < 0 ? Math.min(dt, (end - speed) / slowing) : dt;
        position += (speed + slowing * time / 2) * time;
        speed += slowing * time;
        return dt - time;
    }

    private void push(double volts, double dt) {
        if (dt <= 0) return;
        if (speed == 0 && Math.abs(volts) <= kS) return; // friction holds it
        double way = speed != 0 ? Math.signum(speed) : Math.signum(volts);
        double lasting = (volts - kS * way) / kV; // the speed it would end up with
        double settling = kA / kV, faded = Math.exp(-dt / settling), after = lasting + (speed - lasting) * faded;
        if (after * way < 0) { // it stops on the way, and friction may keep it there
            double stop = settling * Math.log((speed - lasting) / -lasting);
            position += lasting * stop + speed * settling;
            speed = 0;
            if (Math.abs(volts) > kS) push(volts, dt - stop);
            return;
        }
        position += lasting * dt + (speed - lasting) * settling * (1 - faded);
        speed = after;
    }
}
