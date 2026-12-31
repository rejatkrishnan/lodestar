package io.github.rejatkrishnan.lodestar.hardware;

import io.github.rejatkrishnan.lodestar.control.Clock;
import java.util.Collections;
import java.util.List;

/** Finds motors and servos by their name in the robot configuration. */
public interface Devices {
    MotorIO motor(String name);

    ServoIO servo(String name);

    CrServoIO crServo(String name);

    /** Something that sees what is right in front of it: a beam, a switch, or a color or distance sensor. */
    default SensorIO sensor(String name) {
        throw new UnsupportedOperationException("This hardware has no sensors.");
    }

    /** Battery voltage. */
    double voltage();

    /** Reads the battery on every loop instead of now and then. That takes 2 or 3 ms each time, but tuning gets more exact. */
    default void readVoltageOften(boolean often) {}

    /** True if a mechanism may keep what it has learned for the next program. */
    default boolean remembers() {
        return true;
    }

    /** The hubs that everything is plugged into. Simulated robots only know those that can fail. */
    default List<Hub> hubs() {
        return Collections.emptyList();
    }

    /** The time in seconds, for everything on the robot. */
    Clock clock();
}
