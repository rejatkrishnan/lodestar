package io.github.rejatkrishnan.lodestar.mechanism;

/**
 * Where a lift, an arm or a turret should be at every moment of its way, and how fast. It speeds up and slows down evenly, asks for
 * no more than the motor can do, stops at its goal without going past, and stops before its ends.
 */
final class MotionPlan {
    private static final double STEP = 0.002; // seconds

    double position, speed;

    private double low, high, topSpeed, acceleration;
    private double spareUp, spareDown, perSpeed, perAcceleration; // in volts, all 0 when nobody has measured the motor
    private double goal, goalSpeed;
    private double wanted; // the speed that a driver asks for, or 0
    private boolean stopping; // the driver has let go, and it stays where it comes to rest

    /** Between these places, not faster than this, and speeding up and slowing down no harder than this. */
    void limits(double lowest, double highest, double fastest, double hardest) {
        low = lowest;
        high = highest;
        topSpeed = fastest;
        acceleration = hardest;
    }

    /**
     * What the motor can do. The faster it turns, the less is left to speed up.
     *
     * @param up the volts left for moving up, after gravity and friction have had theirs
     * @param down the same for moving down
     */
    void motor(double up, double down, double kV, double kA) {
        spareUp = up;
        spareDown = down;
        perSpeed = kV;
        perAcceleration = kA;
    }

    /** It is here now and moves this fast. */
    void begin(double newPosition, double newSpeed) {
        position = goal = newPosition;
        speed = newSpeed;
        goalSpeed = wanted = 0;
        stopping = false;
    }

    /** On its way to this place, which may move itself. */
    void goTo(double newGoal, double itsSpeed) {
        goal = newGoal;
        goalSpeed = itsSpeed;
        wanted = 0;
        stopping = false;
    }

    /** Moves this fast from now on. With 0 it slows down and stays where it comes to rest. */
    void go(double newSpeed) {
        wanted = newSpeed;
        if (newSpeed != 0) {
            stopping = false;
        } else if (!stopping) {
            goal = restingPlace();
            goalSpeed = 0;
            stopping = true;
        }
    }

    void advance(double seconds) {
        for (double t = seconds; t > 1e-9; t -= STEP) step(Math.min(t, STEP));
    }

    private void step(double dt) {
        double want = wanted;
        if (want == 0) {
            goal += goalSpeed * dt;
            double left = goal - position, closer = speed - goalSpeed;
            if (Math.abs(left) <= Math.abs(closer) * dt + 1e-6 && Math.abs(closer) <= 3 * acceleration * dt) {
                position = goal;
                speed = goalSpeed;
                return;
            }
            want = goalSpeed + Math.signum(left) * canStopWithin(Math.abs(left), dt);
        }
        want = Math.max(-topSpeed, Math.min(topSpeed, want));
        want = Math.max(-canStopWithin(position - low, dt), Math.min(canStopWithin(high - position, dt), want));
        double change = want - speed, most = acceleration;
        if (change * speed >= 0 && perAcceleration > 0) { // it speeds up
            double left = (change > 0 ? spareUp : spareDown) - perSpeed * Math.abs(speed);
            most = Math.max(0.05 * most, Math.min(most, left / perAcceleration));
        }
        speed += Math.max(-most * dt, Math.min(most * dt, change));
        double next = position + speed * dt;
        if (next > high && speed > 0 || next < low && speed < 0) { // it came too fast, but its end stops it anyway
            next = speed > 0 ? Math.max(high, position) : Math.min(low, position);
            speed = 0;
        }
        position = next;
    }

    /** If it goes on this fast for a moment, it can still stop within this distance. */
    private double canStopWithin(double distance, double moment) {
        double less = acceleration * moment;
        return Math.sqrt(less * less + 2 * acceleration * Math.max(0, distance)) - less;
    }

    /** Becomes the same as this one, to look ahead with it. */
    void copy(MotionPlan other) {
        low = other.low;
        high = other.high;
        topSpeed = other.topSpeed;
        acceleration = other.acceleration;
        spareUp = other.spareUp;
        spareDown = other.spareDown;
        perSpeed = other.perSpeed;
        perAcceleration = other.perAcceleration;
        goal = other.goal;
        goalSpeed = other.goalSpeed;
        wanted = other.wanted;
        position = other.position;
        speed = other.speed;
    }

    /** Where it comes to rest if it slows down from now on. That is here, as long as nobody has given it any {@link #limits}. */
    double restingPlace() {
        if (acceleration == 0) return position;
        return Math.max(low, Math.min(high, position + speed * Math.abs(speed) / (2 * acceleration)));
    }

    /** True since the driver has let go. */
    boolean isStopping() {
        return stopping;
    }

    boolean isAtRest() {
        return speed == 0 && wanted == 0 && position == goal;
    }

    /** True if it stops at its goal, and does not have to turn back there first. */
    boolean arrives() {
        if (wanted != 0) return false;
        double left = goal - position, closer = speed - goalSpeed;
        return position == goal || left * closer >= 0 && closer * closer <= 2.2 * acceleration * Math.abs(left);
    }

    /**
     * Something holds the mechanism back, or it is heavier than usual. The plan then waits for it. Otherwise it would jump as soon as it is
     * free.
     *
     * @param most how far ahead the plan may be
     * @return true if it waits
     */
    boolean waitFor(double real, double realSpeed, double most) {
        double ahead = position - real, way = Math.signum(ahead), onward = wanted != 0 ? wanted : goal - real;
        if (Math.abs(ahead) <= most || way * onward < 0) return false; // or it has gone too far by itself
        position = real + way * most;
        if ((speed - realSpeed) * way > 0) speed = realSpeed;
        return true;
    }

    /** It was stuck and is free again. The way to its goal begins anew, from what it does now. */
    void beginAgain(double real, double realSpeed) {
        position = real;
        speed = realSpeed;
    }
}
