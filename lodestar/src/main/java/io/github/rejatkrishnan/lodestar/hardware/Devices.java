package io.github.rejatkrishnan.lodestar.hardware;

import io.github.rejatkrishnan.lodestar.control.Clock;
import java.util.Collections;
import java.util.List;

/** Finds motors and servos by their name in the robot configuration. */
public interface Devices {
    MotorIO motor(String name);

    ServoIO servo(String name);

    CrServoIO crServo(String name);

    /** Battery voltage. */
    double voltage();

    /** Reads the battery on every loop instead of now and then. That takes 2 or 3 ms each time, but tuning gets more exact. */
    default void readVoltageOften(boolean often) {}

    /** The hubs that everything is plugged into. Simulated robots only know those that can fail. */
    default List<Hub> hubs() {
        return Collections.emptyList();
    }

    /** The time in seconds, for everything on the robot. */
    Clock clock();
}
