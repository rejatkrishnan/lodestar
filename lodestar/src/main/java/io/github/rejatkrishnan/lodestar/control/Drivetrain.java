package io.github.rejatkrishnan.lodestar.control;

/** The four mecanum motors and the battery. Implemented by the real hubs and by the simulator. */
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

    /** Battery voltage under the present load. */
    double voltage();
}
