package io.github.rejatkrishnan.lodestar.hardware;

/** A sensor that looks at one place on the robot: a beam, a switch, or one that measures how far away something is. */
public interface SensorIO {
    /** How many inches away something is, or infinity if there is nothing. A sensor that only says yes or no says 0 for yes. */
    double inches();

    /** Whether it takes some milliseconds to read it, so that nobody should do that in every loop. */
    default boolean takesTime() {
        return false;
    }
}
