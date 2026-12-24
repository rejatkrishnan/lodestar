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

    /** How the drive wheels count if the robot has nothing else to measure with, or null. The numbers above are then 0 or false. */
    public final DriveWheels driveWheels;

    public PodCalibration(
            double forwardLeft, double forwardRightLeft, double strafeForward,
            boolean forwardReversed, boolean forwardRightReversed, boolean strafeReversed) {
        this(forwardLeft, forwardRightLeft, strafeForward, forwardReversed, forwardRightReversed, strafeReversed, null);
    }

    private PodCalibration(
            double forwardLeft, double forwardRightLeft, double strafeForward,
            boolean forwardReversed, boolean forwardRightReversed, boolean strafeReversed, DriveWheels driveWheels) {
        this.forwardLeft = forwardLeft;
        this.forwardRightLeft = forwardRightLeft;
        this.strafeForward = strafeForward;
        this.forwardReversed = forwardReversed;
        this.forwardRightReversed = forwardRightReversed;
        this.strafeReversed = strafeReversed;
        this.driveWheels = driveWheels;
    }

    /** The same for a robot that counts how far its drive wheels turn. */
    public PodCalibration with(DriveWheels wheels) {
        return new PodCalibration(forwardLeft, forwardRightLeft, strafeForward,
                forwardReversed, forwardRightReversed, strafeReversed, wheels);
    }

    /** The same wheels, seen from a robot whose position is another point: this far behind and to the right of the one before. */
    public PodCalibration movedBy(double forward, double left) {
        return new PodCalibration(forwardLeft + left, forwardRightLeft + left, strafeForward + forward,
                forwardReversed, forwardRightReversed, strafeReversed, driveWheels);
    }

    /** Wheels at the center of the robot, counting the right way. */
    public static PodCalibration none() {
        return new PodCalibration(0, 0, 0, false, false, false);
    }
}
