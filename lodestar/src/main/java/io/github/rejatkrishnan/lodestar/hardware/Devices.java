package io.github.rejatkrishnan.lodestar.hardware;

import io.github.rejatkrishnan.lodestar.control.Clock;

/** Finds motors and servos by their name in the robot configuration. */
public interface Devices {
    MotorIO motor(String name);

    ServoIO servo(String name);

    CrServoIO crServo(String name);

    /** Battery voltage. */
    double voltage();

    /** Reads the battery on every loop instead of now and then. That takes 2 or 3 ms each time, but tuning gets more exact. */
    default void readVoltageOften(boolean often) {}

    /** The time in seconds, for everything on the robot. */
    Clock clock();
}
