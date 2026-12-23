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

    public DriveModel(
            double kSx, double kSy, double kSw,
            double kVx, double kVy, double kVw,
            double kAx, double kAy, double kAw,
            double maxAccelX, double maxAccelY, double maxAccelW,
            double maxBrakeX, double maxBrakeY,
            double latency) {
        this(kSx, kSy, kSw, kVx, kVy, kVw, kAx, kAy, kAw, maxAccelX, maxAccelY, maxAccelW, maxBrakeX, maxBrakeY,
                latency, 0, 0);
    }

    private DriveModel(
            double kSx, double kSy, double kSw,
            double kVx, double kVy, double kVw,
            double kAx, double kAy, double kAw,
            double maxAccelX, double maxAccelY, double maxAccelW,
            double maxBrakeX, double maxBrakeY,
            double latency, double pivotForward, double pivotLeft) {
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
    }

    /** The same robot, when it turns around a point this far in front of and left of its position. */
    public DriveModel withPivot(double forward, double left) {
        return new DriveModel(kSx, kSy, kSw, kVx, kVy, kVw, kAx, kAy, kAw, maxAccelX, maxAccelY, maxAccelW,
                maxBrakeX, maxBrakeY, latency, forward, left);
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
        return latency < 0.25 && kSx < 6 && kSy < 8 && kSw < 8;
    }
}
