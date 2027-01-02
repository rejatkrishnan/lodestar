package io.github.rejatkrishnan.lodestar.localization;

/**
 * How the encoders of the four drive motors count, for a robot without odometry wheels, or for when those fail. Auto Tune measures it.
 *
 * <p>Wheels always come in this order: front left, front right, back left, back right.
 */
public final class DriveWheels {
    /** True for each encoder that counts down while its wheel rolls forward. */
    public final boolean[] reversed;

    /** How many inches the robot drives ahead when all four encoders count one tick. */
    public final double ahead;

    /**
     * How many inches it slides to the side when each encoder counts one tick, two of them up and two of them down. That is less,
     * because the rollers give way. 0 for plain wheels, which never do that.
     */
    public final double sideways;

    /** How many ticks each encoder counts while the robot turns by one radian. */
    public final double turning;

    /** Which way each wheel rolls when the robot slides to the left, and when it turns to the left. */
    static final double[] LEFT = {-1, 1, 1, -1}, TURN = {-1, 1, -1, 1};

    public DriveWheels(boolean[] reversed, double ahead, double sideways, double turning) {
        this.reversed = reversed.clone();
        this.ahead = ahead;
        this.sideways = sideways;
        this.turning = turning;
    }

    /** Typical numbers, for a robot that has not been tuned: 312 RPM motors and 104 mm wheels on an 18 inch frame. */
    public static DriveWheels untuned() {
        return new DriveWheels(new boolean[] {true, false, true, false}, 0.024, 0.021, 560);
    }

    /** What an encoder has counted, as if it counted up when its wheel rolls forward. */
    double rolled(int wheel, double ticks) {
        return reversed[wheel] ? -ticks : ticks;
    }

    private double rolled(int wheel, double[] ticks) {
        return rolled(wheel, ticks[wheel]);
    }

    /** How far the robot has moved ahead, in inches, when the encoders have counted this much. */
    public double ahead(double[] ticks) {
        return (rolled(0, ticks) + rolled(1, ticks) + rolled(2, ticks) + rolled(3, ticks)) / 4 * ahead;
    }

    /** How far it has moved to the left, in inches. */
    public double left(double[] ticks) {
        double sum = 0;
        for (int i = 0; i < 4; i++) sum += LEFT[i] * rolled(i, ticks);
        return sum / 4 * sideways;
    }

    /** How many ticks of all four belong to turning left. */
    public double turned(double[] ticks) {
        double sum = 0;
        for (int i = 0; i < 4; i++) sum += TURN[i] * rolled(i, ticks);
        return sum / 4;
    }

    /** What an encoder counts while the robot moves this far, in inches and radians. */
    double counts(int wheel, double forward, double left, double turned) {
        double rolls = forward / ahead + slides(wheel, left) + TURN[wheel] * turned * turning;
        return reversed[wheel] ? -rolls : rolls;
    }

    /** How many inches a wheel rolls forward while the robot moves this far, in inches and radians. */
    public double rolls(int wheel, double forward, double left, double turned) {
        return forward + (slides(wheel, left) + TURN[wheel] * turned * turning) * ahead;
    }

    /** What the encoder of a wheel counts because the robot moves so many inches to the left. */
    private double slides(int wheel, double left) {
        return sideways == 0 ? 0 : LEFT[wheel] * left / sideways;
    }

    /** How far its left side has rolled, in inches. That also changes when the robot turns on the spot. */
    double leftSide(double[] ticks) {
        return (rolled(0, ticks) + rolled(2, ticks)) / 2 * ahead;
    }

    /** The same for its right side. */
    double rightSide(double[] ticks) {
        return (rolled(1, ticks) + rolled(3, ticks)) / 2 * ahead;
    }

    /**
     * What an encoder should have counted, going by the one on the other end of its diagonal. Those two wheels roll alike, except for
     * what the robot turns.
     *
     * @param turned how far the robot has turned to the left in the meantime, in radians
     */
    double expected(int wheel, double[] ticks, double turned) {
        double rolled = rolled(3 - wheel, ticks) + 2 * TURN[wheel] * turning * turned;
        return reversed[wheel] ? -rolled : rolled;
    }
}
