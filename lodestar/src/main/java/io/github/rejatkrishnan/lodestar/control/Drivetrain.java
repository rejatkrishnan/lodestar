package io.github.rejatkrishnan.lodestar.control;

/** The four mecanum motors and the battery. Implemented by the real hubs and by the simulator. */
public interface Drivetrain {
    /** Sets motor powers from -1 to 1. Positive always means "this wheel rolls the robot forward". */
    void setPowers(double frontLeft, double frontRight, double backLeft, double backRight);

    /** Battery voltage under the present load. */
    double voltage();
}
