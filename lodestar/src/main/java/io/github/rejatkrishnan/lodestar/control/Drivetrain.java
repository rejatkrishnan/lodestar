package io.github.rejatkrishnan.lodestar.control;

/** The four drive motors and the battery. Implemented by the real hubs and by the simulator. With two motors, each of them counts for both of its side. */
public interface Drivetrain {
    /** Sets motor powers from -1 to 1. Positive always means "this wheel rolls the robot forward". */
    void setPowers(double frontLeft, double frontRight, double backLeft, double backRight);

    /**
     * What a motor draws right now, in amps, or NaN if nobody can tell. The answer takes as long as a third of a loop, so rarely ask.
     *
     * @param motor 0 to 3, in the same order
     */
    default double amps(int motor) {
        return Double.NaN;
    }

    /**
     * False while the hub of a motor does not answer. Then the motor goes on as it was told last. The hub switches it off when it has heard
     * nothing for 2.5 seconds, and if the hub itself has no power, the motor is off right away.
     */
    default boolean listens(int motor) {
        return true;
    }

    /** About when the hub of a motor lost its power the last time, on the robot's clock. Negative infinity if it never did. */
    default double lostPowerAt(int motor) {
        return Double.NEGATIVE_INFINITY;
    }

    /** Battery voltage under the present load. */
    double voltage();
}
