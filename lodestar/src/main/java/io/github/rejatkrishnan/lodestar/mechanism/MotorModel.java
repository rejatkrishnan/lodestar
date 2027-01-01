package io.github.rejatkrishnan.lodestar.mechanism;

import io.github.rejatkrishnan.lodestar.sim.SimMotor;

/**
 * How a motor moves a mechanism. A turning motor makes volts by itself (kV·speed), against the ones it gets. What is left pushes. The
 * gears lose a share of the push, gravity and friction take theirs, and the rest changes the speed (kA·acceleration).
 */
final class MotorModel {
    /** In volts: friction, one unit per second, and one unit per second more in each second. */
    double kS, kV = 1, kA = 1;

    /** The share of its push that gears, belts and chains lose, whichever way it pushes. */
    double loss;

    /** Seconds until new volts reach the motor. */
    double delay;

    /** Whether its own electronics brake it down to the speed that fits its volts, as in many servos. A hub lets a motor coast then. */
    boolean brakesItself;

    /** Where it is now, and how fast it moves. */
    double position, speed;

    MotorModel copy() {
        MotorModel same = new MotorModel();
        same.kS = kS;
        same.kV = kV;
        same.kA = kA;
        same.loss = loss;
        same.delay = delay;
        same.brakesItself = brakesItself;
        same.position = position;
        same.speed = speed;
        return same;
    }

    /**
     * Goes on for so many seconds with the same volts at the motor.
     *
     * @param given what the motor gets
     * @param hold the volts that would just hold the mechanism against gravity
     */
    void move(double given, double hold, double seconds) {
        double left = seconds;
        for (int i = 0; i < 4 && left > 1e-9; i++) left = coasts(given, hold) ? coast(given, hold, left) : push(given, hold, left);
    }

    /** Goes on for so many seconds without any power, as after its hub has lost its own. Nothing but friction and gravity slows it down then. */
    void roll(double hold, double seconds) {
        double left = seconds;
        for (int i = 0; i < 2 && left > 1e-9; i++) {
            if (speed == 0 && Math.abs(hold) <= kS) return;
            double way = Math.signum(speed != 0 ? speed : -hold), faster = -(hold + kS * way) / kA;
            boolean stops = faster * way < 0 && speed / -faster < left;
            double time = stops ? speed / -faster : left;
            position += (speed + faster * time / 2) * time;
            speed = stops ? 0 : speed + faster * time;
            left -= time;
        }
    }

    /** With less power than the motor makes by itself, a hub lets it coast. Only friction and gravity change its speed then. */
    private boolean coasts(double given, double hold) {
        if (brakesItself) return false; // see push
        return given * speed > 0 && isTooFast(given, hold, Math.signum(speed));
    }

    /** @return the time left when it has become slow enough for the motor to push again */
    private double coast(double given, double hold, double seconds) {
        double slowing = -(hold + kS * Math.signum(speed)) / kA, end = given / kV;
        double time = slowing * speed < 0 ? Math.min(seconds, (end - speed) / slowing) : seconds;
        position += (speed + slowing * time / 2) * time;
        speed = time < seconds ? end : speed + slowing * time;
        return seconds - time;
    }

    /** @return the time left when it stops on the way, or when gravity makes it so fast that it coasts */
    private double push(double given, double hold, double seconds) {
        if (speed == 0 && Math.abs(given - hold) <= kS + loss * Math.abs(given)) return 0; // friction holds it
        double way = Math.signum(speed != 0 ? speed : given - hold);
        boolean slows = brakesItself && given * way > 0 && isTooFast(given, hold, way); // the servo brakes it down to its speed
        double share = given * way > 0 && !slows ? 1 - loss : 1 + loss;
        double lasting = (given * share - hold - kS * way) / (kV * share); // the speed it would end up with
        double settling = kA / (kV * share), end = given * way > 0 ? given / kV : lasting;
        if (lasting * way < 0 && !slows) end = 0;
        boolean ends = slows ? (end - lasting) * way > 0 : (lasting - end) * way > 0 || lasting * way < 0;
        double time = ends ? settling * Math.log((speed - lasting) / (end - lasting)) : seconds;
        if (time < seconds) {
            position += lasting * time + (speed - end) * settling;
            speed = end;
            return seconds - time;
        }
        double faded = Math.exp(-seconds / settling);
        position += lasting * seconds + (speed - lasting) * settling * (1 - faded);
        speed = lasting + (speed - lasting) * faded;
        return 0;
    }

    /** Whether it turns faster this way than its volts would turn it, or is about to. */
    private boolean isTooFast(double given, double hold, double way) {
        double more = kV * Math.abs(speed) - Math.abs(given);
        return Math.abs(more) > 1e-9 * Math.abs(given) ? more > 0 : (hold + kS * way) * way < 0;
    }

    /**
     * Makes simulated motors move like this.
     *
     * @param all the motors on one shaft, first the one with the encoder
     * @param size how many ticks one unit has
     */
    void match(SimMotor[] all, double size) {
        all[0].freeSpeed = 12 / kV * size;
        all[0].timeConstant = Math.max(0.005, kA / kV);
        all[0].friction = kS / 12;
        all[0].gearLoss = loss;
        for (SimMotor each : all) {
            if (each.isServo) each.coasts = !brakesItself;
            else each.delay = delay;
        }
    }

    /** The volts for a push that has to come out of the gears this strong while it moves at this speed. */
    double voltsFor(double push, double atSpeed) {
        return kV * atSpeed + push / (1 - loss * Math.signum(push * atSpeed));
    }
}
