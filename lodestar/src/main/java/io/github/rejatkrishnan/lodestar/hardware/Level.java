package io.github.rejatkrishnan.lodestar.hardware;

/** Says how far the robot leans. Auto Tune watches it to notice when wheels leave the floor. */
public interface Level {
    /** Call this while the robot stands still on all its wheels. The lean is counted from there. */
    void reset();

    /**
     * How far the robot leans now, in any direction, in degrees. It adds up what the gyro says, so call it at least
     * 30 times a second. Every call takes a few milliseconds on a real robot.
     */
    double lean();
}
