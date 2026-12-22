package io.github.rejatkrishnan.lodestar.hardware;

/** Finds motors and servos by their name in the robot configuration. */
public interface Devices {
    MotorIO motor(String name);

    ServoIO servo(String name);

    CrServoIO crServo(String name);

    /** Battery voltage. */
    double voltage();
}
