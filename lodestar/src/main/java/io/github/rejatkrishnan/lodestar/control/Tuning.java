package io.github.rejatkrishnan.lodestar.control;

/**
 * The few choices the auto-tuner cannot make for you. The defaults suit almost every robot. If you
 * change one, change {@link #responsiveness} first.
 */
public final class Tuning {
    /**
     * How hard the robot fights to stay on the path. 1 is the default. Try 0.8 if the robot shakes, and
     * 1.2 if it is steady but slow to correct.
     */
    public double responsiveness = 1.0;

    /**
     * How much of the tire grip to use when planning speeds, from 0 to 1. Lower it if the robot slides
     * past the end of paths.
     */
    public double grip = 0.65;

    /**
     * The hardest push the robot may get, forward, backward or sideways, in inches per second squared. A tall
     * robot lifts its wheels before its tires slip, and this keeps them on the floor. The default is more than
     * tires can do, so it limits nothing.
     */
    public double maxAcceleration = NO_LIMIT;

    private static final double NO_LIMIT = 400;

    /** True when {@link #maxAcceleration} is low enough to matter. */
    public boolean limitsAcceleration() {
        return maxAcceleration < NO_LIMIT;
    }

    /** The hardest push the robot may get, in in/s^2. */
    public double hardestPush() {
        return limitsAcceleration() ? maxAcceleration : 1e6;
    }

    /** A path counts as finished when the robot is this close, in inches. */
    public double positionTolerance = 0.5;

    /** A path counts as finished when the heading is this close, in degrees. */
    public double headingTolerance = 1.5;

    /** A path counts as finished when the robot is slower than this, in inches per second. */
    public double speedTolerance = 3;

    /** Seconds allowed for settling at the end of a path before moving on anyway. */
    public double settleTimeout = 0.6;

    /** How quickly the last inch of a path is closed, per second. */
    double stopping = 34;

    /** Sideways correction gives up this share of the grip to keep the robot moving forward. */
    double correctionShare = 0.95;

    double velocityGain() {
        return 20 * responsiveness;
    }

    double positionGain() {
        return 7.5 * responsiveness;
    }

    double stoppingGain() {
        return stopping * responsiveness;
    }

    double headingGain() {
        return 8.5 * responsiveness;
    }

    double headingVelocityGain() {
        return 22 * responsiveness;
    }
}
