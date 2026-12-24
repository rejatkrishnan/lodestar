package io.github.rejatkrishnan.lodestar.control;

/**
 * The few choices the auto-tuner cannot make for you. The defaults suit almost every robot. If you
 * change one, change {@link #responsiveness} first.
 */
public final class Tuning {
    /**
     * How hard the robot fights to stay on the path. 1 is the default. A robot that shakes notices that and corrects
     * itself more gently, and the page of that run then says which number to write here.
     */
    public double responsiveness = 1.0;

    /**
     * How much of the tire grip to use when planning speeds, from 0 to 1. Lower it if the robot slides
     * past the end of paths.
     */
    public double grip = 0.65;

    /**
     * The hardest push the robot may get, forward, backward or sideways, in inches per second squared. A tall
     * robot lifts its wheels before its tires slip, and this keeps them on the floor. Auto Tune finds out by itself
     * how much such a robot can take, so this is only needed to go lower. The default limits nothing.
     */
    public double maxAcceleration = NO_LIMIT;

    private static final double NO_LIMIT = 400;
    private double measured = NO_LIMIT;

    /** A wheel has to do no more than this share of what it can. To get the last bit out of it, it would have to slip a lot. */
    double fullest = 0.97;

    /** The same two for a robot that has to spare its wheels. */
    private static final double SPARED = 110, SPARED_SHARE = 0.65;

    private boolean spares;

    /**
     * Makes the robot gentler to its wheels, because it counts how far they turn instead of odometry wheels. Each time they slip, it
     * loses a bit of its place. The harder they push, the more they slip.
     */
    public void goesByDriveWheels() {
        maxAcceleration = SPARED;
        fullest = SPARED_SHARE;
    }

    /** The same only for now, because the drive wheels stand in for the odometry. A driver may still do with them what they want. */
    public void spareWheels(boolean now) {
        spares = now;
    }

    double fullest() {
        return spares ? Math.min(SPARED_SHARE, fullest) : fullest;
    }

    /** Sets what Auto Tune found out: pushed harder than this, in in/s^2, the robot could lift its wheels. */
    public void staysDownUpTo(double push) {
        measured = push;
    }

    /** True when there is a limit that is low enough to matter. */
    public boolean limitsAcceleration() {
        return Math.min(maxAcceleration, measured) < NO_LIMIT;
    }

    /** The hardest push the robot may get, in in/s^2. */
    public double hardestPush() {
        return spares ? Math.min(SPARED, hardestPushByHand()) : hardestPushByHand();
    }

    /** The same while a driver drives. */
    double hardestPushByHand() {
        return limitsAcceleration() ? Math.min(maxAcceleration, measured) : 1e6;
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
    double stopping = 53;

    /** Sideways correction gives up this share of the grip to keep the robot moving forward. */
    double correctionShare = 0.95;

    double velocityGain() {
        return 46 * responsiveness;
    }

    double positionGain() {
        return 17 * responsiveness;
    }

    double stoppingGain() {
        return stopping * responsiveness;
    }

    double headingGain() {
        return 16 * responsiveness;
    }

    double headingVelocityGain() {
        return 56 * responsiveness;
    }
}
