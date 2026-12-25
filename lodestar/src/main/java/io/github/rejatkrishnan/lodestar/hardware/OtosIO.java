package io.github.rejatkrishnan.lodestar.hardware;

/** A SparkFun OTOS as it is. One version talks to a real one, and another one lives in the simulator. */
public interface OtosIO {
    /**
     * What it says about itself, in inches, radians and seconds. Everything goes along its own two axes, the way they pointed when it
     * began to count.
     */
    final class Reading {
        /** Where it is. The heading is between half a turn to the right and half a turn to the left. */
        public double x, y, heading;

        /** How fast it moves and turns. */
        public double vx, vy, turning;

        /** False while it cannot make out the floor and goes by its accelerometer instead. */
        public boolean seesFloor = true;

        /** True when it says that one of its two chips does not work any more. */
        public boolean broken;
    }

    /** Asks for all of that at once. Returns false if there was no answer. */
    boolean read(Reading into);

    /** Makes it go on counting from this place, with a heading of 0. It also takes back whatever other programs have set. */
    void beginAt(double x, double y);

    /**
     * Starts to measure what its gyro and its accelerometer say while it stands still, which takes 0.6 seconds.
     *
     * @param wait true to come back only when that is done
     */
    void calibrate(boolean wait);

    /** True while it is at that. */
    boolean isCalibrating();
}
