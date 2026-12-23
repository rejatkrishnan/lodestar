package io.github.rejatkrishnan.lodestar.control;

/**
 * What the auto-tuner learned about a mecanum robot: how many volts it takes to hold a speed and to
 * change it, in each of the three directions the robot can move.
 *
 * <p>For each axis: {@code volts = kS * sign(v) + kV * v + kA * a}. Distances are inches and angles are
 * radians. You never write these numbers by hand. Run "Lodestar 1: Auto Tune" and it saves
 * them on the robot.
 */
public final class DriveModel {
    /** Volts to overcome friction. */
    public final double kSx, kSy, kSw;

    /** Volts per (inch/second), or per (radian/second) for turning. */
    public final double kVx, kVy, kVw;

    /** Volts per (inch/second^2), or per (radian/second^2) for turning. */
    public final double kAx, kAy, kAw;

    /** The hardest the tires can push before they slip: in/s^2, in/s^2 and rad/s^2. */
    public final double maxAccelX, maxAccelY, maxAccelW;

    /** The hardest the robot can brake, in in/s^2. Rolling drag helps, so this is more than maxAccel. */
    public final double maxBrakeX, maxBrakeY;

    /** Seconds between a motor command and the robot visibly reacting to it. */
    public final double latency;

    /**
     * Where the robot turns around, in inches in front of and left of the point that counts as its position.
     * Usually that is the middle of its wheels, which need not be the middle of its frame.
     */
    public final double pivotForward, pivotLeft;

    private final double[][] pulls;

    public DriveModel(
            double kSx, double kSy, double kSw,
            double kVx, double kVy, double kVw,
            double kAx, double kAy, double kAw,
            double maxAccelX, double maxAccelY, double maxAccelW,
            double maxBrakeX, double maxBrakeY,
            double latency) {
        this(kSx, kSy, kSw, kVx, kVy, kVw, kAx, kAy, kAw, maxAccelX, maxAccelY, maxAccelW, maxBrakeX, maxBrakeY,
                latency, 0, 0, new double[3][4]);
    }

    private DriveModel(
            double kSx, double kSy, double kSw,
            double kVx, double kVy, double kVw,
            double kAx, double kAy, double kAw,
            double maxAccelX, double maxAccelY, double maxAccelW,
            double maxBrakeX, double maxBrakeY,
            double latency, double pivotForward, double pivotLeft, double[][] pulls) {
        this.kSx = kSx;
        this.kSy = kSy;
        this.kSw = kSw;
        this.kVx = kVx;
        this.kVy = kVy;
        this.kVw = kVw;
        this.kAx = kAx;
        this.kAy = kAy;
        this.kAw = kAw;
        this.maxAccelX = maxAccelX;
        this.maxAccelY = maxAccelY;
        this.maxAccelW = maxAccelW;
        this.maxBrakeX = maxBrakeX;
        this.maxBrakeY = maxBrakeY;
        this.latency = latency;
        this.pivotForward = pivotForward;
        this.pivotLeft = pivotLeft;
        this.pulls = pulls;
    }

    /** The same robot, when it turns around a point this far in front of and left of its position. */
    public DriveModel withPivot(double forward, double left) {
        return new DriveModel(kSx, kSy, kSw, kVx, kVy, kVw, kAx, kAy, kAw, maxAccelX, maxAccelY, maxAccelW,
                maxBrakeX, maxBrakeY, latency, forward, left, pulls);
    }

    /** The same robot, when it pulls to the side like this, see {@link #pulls}. */
    public DriveModel withPulls(double[][] pulls) {
        double[][] copy = {pulls[0].clone(), pulls[1].clone(), pulls[2].clone()};
        return new DriveModel(kSx, kSy, kSw, kVx, kVy, kVw, kAx, kAy, kAw, maxAccelX, maxAccelY, maxAccelW,
                maxBrakeX, maxBrakeY, latency, pivotForward, pivotLeft, copy);
    }

    /**
     * What the robot does by itself when it is pushed in another direction, for example because one of its wheels stands on the
     * floor more lightly than the others. The first row is about moving ahead, the second about moving to the left and the third
     * about turning to the left. In each row are the volts for each volt of the hardest push forward, backward, to the left and to
     * the right. With 0.2 in the third row, first number, a robot that takes off forward as hard as it can also turns to the left,
     * as if a fifth of the push went into turning. With a gentle push it does not.
     */
    public double[][] pulls() {
        return new double[][] {pulls[0].clone(), pulls[1].clone(), pulls[2].clone()};
    }

    /** A {@link #twist} of this much, one way or the other, is worth mending. */
    public static final double TWISTED = 0.04;

    /**
     * Whether the robot stands unevenly on its four wheels, judged by how it turns when it is pushed. Near 0 it stands well. Above
     * 0 the front left and back right wheels carry less of its weight than the other two, and below 0 they carry more.
     */
    public double twist() {
        return twist(pulls);
    }

    /** Wheels that carry little slip first. So the robot turns one way when it is pushed ahead or back, and the other way sideways. */
    static double twist(double[][] pulls) {
        double[] turns = pulls[2];
        return (turns[0] - turns[1] - turns[2] + turns[3]) / 4;
    }

    /**
     * A cautious guess for a typical 25 to 35 lb FTC robot on 312 RPM motors and 104 mm wheels. Good
     * enough to drive around before tuning, and never as good as tuning.
     */
    public static DriveModel untuned() {
        return new DriveModel(
                0.9, 1.6, 1.0,
                0.170, 0.195, 1.45,
                0.034, 0.042, 0.30,
                140, 115, 17,
                150, 125,
                0.035);
    }

    /** Top forward speed at a battery voltage, in inches per second. */
    public double topSpeedForward(double volts) {
        return Math.max(1, (volts - kSx) / kVx);
    }

    /** Top sideways speed at a battery voltage, in inches per second. */
    public double topSpeedStrafe(double volts) {
        return Math.max(1, (volts - kSy) / kVy);
    }

    /** Top turning speed at a battery voltage, in radians per second. */
    public double topSpeedTurn(double volts) {
        return Math.max(0.5, (volts - kSw) / kVw);
    }

    /** True when every number is one a real robot could have. */
    public boolean isPlausible() {
        double[] positive = {kVx, kVy, kVw, kAx, kAy, kAw, maxAccelX, maxAccelY, maxAccelW, maxBrakeX, maxBrakeY};
        for (double v : positive) {
            if (!(v > 0) || Double.isInfinite(v)) return false;
        }
        double[] nonNegative = {kSx, kSy, kSw, latency};
        for (double v : nonNegative) {
            if (!(v >= 0) || Double.isInfinite(v)) return false;
        }
        for (double[] row : pulls) for (double pull : row) if (!(Math.abs(pull) <= PullFinder.MOST)) return false;
        return latency < 0.25 && kSx < 6 && kSy < 8 && kSw < 8;
    }
}
