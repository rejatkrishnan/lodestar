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

    /**
     * Volts that hold a wheel back whenever it moves to the side, even a little and while it rolls ahead. Its rollers only turn then,
     * and they don't turn easily. When the robot turns, its front moves to one side and its back to the other.
     */
    final double rollers;

    /** The front wheels are about so many inches in front of the middle, and the back ones as many behind it. */
    final double reach;

    /** Volts that hold the robot back when it turns, besides its rollers, because it twists its wheels on the floor. */
    final double scrubs;

    /** Volts per (inch/second), or per (radian/second) for turning. */
    public final double kVx, kVy, kVw;

    /** Volts per (inch/second^2), or per (radian/second^2) for turning. */
    public final double kAx, kAy, kAw;

    /**
     * Volts per (inch/second^2) that a motor needs to speed up itself and its wheel, besides the robot. A robot that drives and turns at
     * once needs that to follow a straight line, because each wheel changes its speed all the time. FTC motors are all alike inside and
     * only have different gears, so this follows from how fast they turn: a slow motor has to speed up its own insides much more.
     */
    final double itself;

    /** The hardest the tires can push before they slip: in/s^2, in/s^2 and rad/s^2. */
    public final double maxAccelX, maxAccelY, maxAccelW;

    /** The hardest the robot can brake, in in/s^2. Rolling drag helps, so this is more than maxAccel. */
    public final double maxBrakeX, maxBrakeY;

    /**
     * How hard the wheels could push before they slip, compared with {@link #maxAccelX} and {@link #maxAccelY}. It is more than 1 if
     * the motors are too weak for the tires. 1 also stands for a robot that nobody measured it on.
     */
    public final double holds;

    /** Seconds from the moment the motors get a command until the robot visibly reacts to it. */
    public final double latency;

    /**
     * Where the robot turns around, in inches in front of and left of the point that counts as its position.
     * Usually that is the middle of its wheels, which need not be the middle of its frame.
     */
    public final double pivotForward, pivotLeft;

    /** How far the battery's voltage drops for each volt that the motors get, see {@link BatteryModel}. 0 if nobody measured it. */
    public final double batterySag;

    /**
     * How the robot's weight stands on its wheels, as shares of what each wheel usually carries. All three are 0 if the frame is
     * straight and the weight sits in the middle of the wheels.
     *
     * <p>With a twist of 0.2, the front left and back right wheels carry a fifth less than usual, and the other two a fifth more.
     * With 0.2 for {@code weightAhead}, the front wheels carry a fifth more and the back wheels a fifth less, and with 0.2 for
     * {@code weightLeft} it is the same for the left and the right ones. The wheels that carry little slip first. So such a robot
     * turns or slides to the side whenever it takes off, unless Lodestar steers against that.
     */
    public final double twist, weightAhead, weightLeft;

    /** A {@link #twist} of this much, one way or the other, is worth mending. */
    public static final double TWISTED = 0.1;

    /** Of what the wheels hold ahead and to the side, a robot can use at least this share for turning. */
    private static final double TURNS = 0.9;

    public DriveModel(
            double kSx, double kSy, double kSw,
            double kVx, double kVy, double kVw,
            double kAx, double kAy, double kAw,
            double maxAccelX, double maxAccelY, double maxAccelW,
            double maxBrakeX, double maxBrakeY,
            double latency) {
        this(kSx, kSy, kSw, kVx, kVy, kVw, kAx, kAy, kAw, maxAccelX, maxAccelY, maxAccelW, maxBrakeX, maxBrakeY,
                latency, 1, 0, 0, 0, 0, 0, 0);
    }

    private DriveModel(
            double kSx, double kSy, double kSw,
            double kVx, double kVy, double kVw,
            double kAx, double kAy, double kAw,
            double maxAccelX, double maxAccelY, double maxAccelW,
            double maxBrakeX, double maxBrakeY,
            double latency, double holds, double pivotForward, double pivotLeft, double batterySag,
            double twist, double weightAhead, double weightLeft) {
        this.kSx = kSx;
        this.kSy = kSy;
        this.kSw = kSw;
        rollers = Math.max(0, kSy - kSx);
        reach = kVw / kVx / 2;
        scrubs = Math.max(0, kSw - kSx - rollers / 2);
        itself = 0.042 * kVx + 0.00023 / kVx;
        this.kVx = kVx;
        this.kVy = kVy;
        this.kVw = kVw;
        this.kAx = kAx;
        this.kAy = kAy;
        this.kAw = kAw;
        this.maxAccelX = maxAccelX;
        this.maxAccelY = maxAccelY;
        // Many robots turn as fast as they can within a tenth of a second. That is too quick to see how hard they push. But a wheel holds
        // the same whichever way it pushes, so what they hold ahead and to the side tells it, too.
        double holdsAhead = kAx * maxAccelX, holdsAside = kAy * maxAccelY + rollers;
        this.maxAccelW = Math.max(maxAccelW, TURNS * 2 / (1 / holdsAhead + 1 / holdsAside) / kAw);
        this.maxBrakeX = maxBrakeX;
        this.maxBrakeY = maxBrakeY;
        this.latency = latency;
        this.holds = holds;
        this.pivotForward = pivotForward;
        this.pivotLeft = pivotLeft;
        this.batterySag = batterySag;
        this.twist = twist;
        this.weightAhead = weightAhead;
        this.weightLeft = weightLeft;
    }

    /** The same robot, when it turns around a point this far in front of and left of its position. */
    public DriveModel withPivot(double forward, double left) {
        return new DriveModel(kSx, kSy, kSw, kVx, kVy, kVw, kAx, kAy, kAw, maxAccelX, maxAccelY, maxAccelW,
                maxBrakeX, maxBrakeY, latency, holds, forward, left, batterySag, twist, weightAhead, weightLeft);
    }

    /** The same robot, with wheels that hold this much, see {@link #holds}. */
    public DriveModel withHolds(double holds) {
        return new DriveModel(kSx, kSy, kSw, kVx, kVy, kVw, kAx, kAy, kAw, maxAccelX, maxAccelY, maxAccelW,
                maxBrakeX, maxBrakeY, latency, holds, pivotForward, pivotLeft, batterySag, twist, weightAhead, weightLeft);
    }

    /** The same robot, when its weight stands on its wheels like this, see {@link #twist}. */
    public DriveModel withWeight(double twist, double ahead, double left) {
        return new DriveModel(kSx, kSy, kSw, kVx, kVy, kVw, kAx, kAy, kAw, maxAccelX, maxAccelY, maxAccelW,
                maxBrakeX, maxBrakeY, latency, holds, pivotForward, pivotLeft, batterySag, twist, ahead, left);
    }

    /** The same robot, with a battery that drops this far for each volt that the motors get. */
    public DriveModel withBatterySag(double sag) {
        return new DriveModel(kSx, kSy, kSw, kVx, kVy, kVw, kAx, kAy, kAw, maxAccelX, maxAccelY, maxAccelW,
                maxBrakeX, maxBrakeY, latency, holds, pivotForward, pivotLeft, sag, twist, weightAhead, weightLeft);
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
                0.030);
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
        double[] positive = {kVx, kVy, kVw, kAx, kAy, kAw, maxAccelX, maxAccelY, maxAccelW, maxBrakeX, maxBrakeY, holds};
        for (double v : positive) {
            if (!(v > 0) || Double.isInfinite(v)) return false;
        }
        double[] nonNegative = {kSx, kSy, kSw, latency, batterySag};
        for (double v : nonNegative) {
            if (!(v >= 0) || Double.isInfinite(v)) return false;
        }
        double[] uneven = {twist, weightAhead, weightLeft};
        for (double v : uneven) if (!(Math.abs(v) <= LoadFinder.MOST)) return false;
        return latency < 0.25 && kSx < 6 && kSy < 8 && kSw < 8;
    }
}
