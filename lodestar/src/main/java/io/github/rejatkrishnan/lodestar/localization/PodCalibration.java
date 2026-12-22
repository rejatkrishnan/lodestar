package io.github.rejatkrishnan.lodestar.localization;

/** Where the odometry wheels are and which way they count. Measured by the auto-tuner. */
public final class PodCalibration {
    /** How far left of the robot's center the forward wheel (or the left one of two) is. Inches. */
    public final double forwardLeft;

    /** How far left of center the right-hand forward wheel is, so usually negative. Three wheels only. */
    public final double forwardRightLeft;

    /** How far in front of the robot's center the sideways wheel is. Inches. */
    public final double strafeForward;

    public final boolean forwardReversed;
    public final boolean forwardRightReversed;
    public final boolean strafeReversed;

    public PodCalibration(
            double forwardLeft, double forwardRightLeft, double strafeForward,
            boolean forwardReversed, boolean forwardRightReversed, boolean strafeReversed) {
        this.forwardLeft = forwardLeft;
        this.forwardRightLeft = forwardRightLeft;
        this.strafeForward = strafeForward;
        this.forwardReversed = forwardReversed;
        this.forwardRightReversed = forwardRightReversed;
        this.strafeReversed = strafeReversed;
    }

    /** Wheels at the center of the robot, counting the right way. */
    public static PodCalibration none() {
        return new PodCalibration(0, 0, 0, false, false, false);
    }
}
