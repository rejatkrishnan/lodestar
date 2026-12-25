package io.github.rejatkrishnan.lodestar.localization;

/** Where the odometry wheels are, or a sensor in place of them, and which way they count. Measured by the auto-tuner. */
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

    /**
     * Only for a sensor that looks at the floor: how far it is turned to the left from the robot's front, in radians, and how many inches
     * the robot moves for each inch that it counts. It sits where the two odometry wheels would be. For wheels, these are 0 and 1.
     */
    public final double angle, scale;

    /**
     * How the drive wheels count, or null if nobody has measured that. Without odometry wheels the robot goes by them, and the numbers
     * above are 0 or false. With odometry wheels they are for when those fail.
     */
    public final DriveWheels driveWheels;

    public PodCalibration(
            double forwardLeft, double forwardRightLeft, double strafeForward,
            boolean forwardReversed, boolean forwardRightReversed, boolean strafeReversed) {
        this(forwardLeft, forwardRightLeft, strafeForward, forwardReversed, forwardRightReversed, strafeReversed, 0, 1, null);
    }

    private PodCalibration(
            double forwardLeft, double forwardRightLeft, double strafeForward,
            boolean forwardReversed, boolean forwardRightReversed, boolean strafeReversed, double angle, double scale,
            DriveWheels driveWheels) {
        this.forwardLeft = forwardLeft;
        this.forwardRightLeft = forwardRightLeft;
        this.strafeForward = strafeForward;
        this.forwardReversed = forwardReversed;
        this.forwardRightReversed = forwardRightReversed;
        this.strafeReversed = strafeReversed;
        this.angle = angle;
        this.scale = scale;
        this.driveWheels = driveWheels;
    }

    /** The same with what is known about the drive wheels, or null. */
    public PodCalibration with(DriveWheels wheels) {
        return new PodCalibration(forwardLeft, forwardRightLeft, strafeForward,
                forwardReversed, forwardRightReversed, strafeReversed, angle, scale, wheels);
    }

    /** One sensor that looks at the floor, in place of two wheels. It points this way, and counts like this. */
    public PodCalibration pointing(double newAngle, double newScale) {
        return new PodCalibration(forwardLeft, forwardRightLeft, strafeForward,
                forwardReversed, forwardRightReversed, strafeReversed, newAngle, newScale, driveWheels);
    }

    /** The same wheels, seen from a robot whose position is another point: this far behind and to the right of the one before. */
    public PodCalibration movedBy(double forward, double left) {
        return new PodCalibration(forwardLeft + left, forwardRightLeft + left, strafeForward + forward,
                forwardReversed, forwardRightReversed, strafeReversed, angle, scale, driveWheels);
    }

    /** Wheels at the center of the robot, counting the right way. */
    public static PodCalibration none() {
        return new PodCalibration(0, 0, 0, false, false, false);
    }
}
