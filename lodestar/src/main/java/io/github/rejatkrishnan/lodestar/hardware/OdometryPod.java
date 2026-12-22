package io.github.rejatkrishnan.lodestar.hardware;

/** The kind of odometry wheel, which says how many encoder ticks make an inch. */
public final class OdometryPod {
    /** goBILDA 4-Bar Odometry Pod, 32 mm wheel. */
    public static final OdometryPod GOBILDA_4_BAR = new OdometryPod(19.89436789 * 25.4);

    /** goBILDA Swingarm Odometry Pod, 48 mm wheel. */
    public static final OdometryPod GOBILDA_SWINGARM = new OdometryPod(13.26291192 * 25.4);

    /** 35 mm wheel on a REV Through Bore Encoder. */
    public static final OdometryPod REV_35_MM = wheel(35 / 25.4, 8192);

    public final double ticksPerInch;

    private OdometryPod(double ticksPerInch) {
        this.ticksPerInch = ticksPerInch;
    }

    /** Any other wheel: its diameter in inches, and encoder ticks in one turn. */
    public static OdometryPod wheel(double diameterInches, double ticksPerTurn) {
        return new OdometryPod(ticksPerTurn / (Math.PI * diameterInches));
    }

    public static OdometryPod ticksPerInch(double value) {
        return new OdometryPod(value);
    }

    /**
     * Corrects the scale after a tape-measure check: push the robot a known distance and give what the
     * robot reported.
     */
    public OdometryPod corrected(double actualInches, double reportedInches) {
        return new OdometryPod(ticksPerInch * reportedInches / actualInches);
    }
}
