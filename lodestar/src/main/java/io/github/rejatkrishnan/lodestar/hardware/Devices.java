package io.github.rejatkrishnan.lodestar.hardware;

import io.github.rejatkrishnan.lodestar.control.Clock;

/** Finds motors and servos by their name in the robot configuration. */
public interface Devices {
    MotorIO motor(String name);

    ServoIO servo(String name);

    CrServoIO crServo(String name);

    /** Battery voltage. */
    double voltage();

    /** The time in seconds, for everything on the robot. */
    Clock clock();
}
