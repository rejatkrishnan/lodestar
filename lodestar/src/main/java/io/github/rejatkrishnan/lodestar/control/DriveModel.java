package io.github.rejatkrishnan.lodestar.control;

/**
 * What the auto-tuner learned about a robot's drivetrain: how many volts it takes to hold a speed and to
 * change it, in each of the three directions the robot can move.
 *
 * <p>For each axis: {@code volts = kS * sign(v) + kV * v + kA * a}. Distances are inches and angles are
 * radians. You never write these numbers by hand. Run "Lodestar 1: Auto Tune" and it saves
 * them on the robot.
 *
 * <p>Plain wheels can't push a robot to the side. Its numbers for that are the same as those for driving ahead then, and only
 * {@link #maxAccelY} and {@link #maxBrakeY} mean something: how hard its tires hold it in a bend.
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

    /** True if the robot has plain wheels. They only roll ahead and back, so it can't slide to the side, whatever its motors do. */
    public final boolean plain;

    /** True for plain wheels with rubber at both ends of the robot. Some of them have to slide to the side whenever it turns. */
    public final boolean scrapes;

    /**
     * How many inches the weight of a robot with plain wheels is in front of the point that it turns around, as {@link #weightAhead}
     * tells it. Omni wheels slide to the side, so a robot with two of them in front turns around the middle of its back wheels. In a
     * bend, its weight then wants to go straight on, and turns it back. And when it turns around, its weight pulls it ahead like a stone
     * on a string. What the motors need to speed up themselves makes this look a little less than it is, and {@link #swings} is the true
     * one, which the tires feel.
     */
    final double leads, swings;

    /** A {@link #twist} of this much, one way or the other, is worth mending. */
    public static final double TWISTED = 0.1;

    /** The most that can be true for {@link #weightAhead} with plain wheels. They may turn the robot around a point at one of its ends. */
    private static final double FARTHEST = 3;

    /**
     * Wheels scrape if that takes more than this share of what all of them hold. Nobody knows how much that is if only the encoders of
     * the motors have been there when the robot was tuned. Usually, it is at least enough for so many in/s^2.
     */
    private static final double SCRAPES = 0.15, HOLDS = 250;

    /** A robot with plain wheels never turns so fast that its own weight takes more than this share of what its tires hold. */
    private static final double PULLED = 0.5;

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
                latency, 1, 0, 0, 0, 0, 0, 0, false);
    }

    private DriveModel(
            double kSx, double kSy, double kSw,
            double kVx, double kVy, double kVw,
            double kAx, double kAy, double kAw,
            double maxAccelX, double maxAccelY, double maxAccelW,
            double maxBrakeX, double maxBrakeY,
            double latency, double holds, double pivotForward, double pivotLeft, double batterySag,
            double twist, double weightAhead, double weightLeft, boolean plain) {
        this.plain = plain;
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
        leads = plain ? weightAhead * reach : 0;
        swings = leads * kAx / Math.max(0.3 * kAx, kAx - itself);
        if (plain) {
            // While its wheels turn it, they also have to push its weight to the side.
            double turning = kAw / kAx / maxAccelX, aside = swings / maxAccelY;
            this.maxAccelW = Math.min(maxAccelW, 1 / Math.sqrt(turning * turning + aside * aside));
        } else {
            // Many robots turn as fast as they can within a tenth of a second. That is too quick to see how hard they push. But a wheel holds
            // the same whichever way it pushes, so what they hold ahead and to the side tells it, too.
            double holdsAhead = kAx * maxAccelX, holdsAside = kAy * maxAccelY + rollers;
            this.maxAccelW = Math.max(maxAccelW, TURNS * 2 / (1 / holdsAhead + 1 / holdsAside) / kAw);
        }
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
        scrapes = plain && scrubs > SCRAPES * kAx * Math.max(HOLDS, maxBrakeX);
    }

    /** The same robot, when it turns around a point this far in front of and left of its position. */
    public DriveModel withPivot(double forward, double left) {
        return new DriveModel(kSx, kSy, kSw, kVx, kVy, kVw, kAx, kAy, kAw, maxAccelX, maxAccelY, maxAccelW,
                maxBrakeX, maxBrakeY, latency, holds, forward, left, batterySag, twist, weightAhead, weightLeft, plain);
    }

    /** The same robot, with wheels that hold this much, see {@link #holds}. */
    public DriveModel withHolds(double holds) {
        return new DriveModel(kSx, kSy, kSw, kVx, kVy, kVw, kAx, kAy, kAw, maxAccelX, maxAccelY, maxAccelW,
                maxBrakeX, maxBrakeY, latency, holds, pivotForward, pivotLeft, batterySag, twist, weightAhead, weightLeft, plain);
    }

    /** The same robot, when its weight stands on its wheels like this, see {@link #twist}. */
    public DriveModel withWeight(double twist, double ahead, double left) {
        return new DriveModel(kSx, kSy, kSw, kVx, kVy, kVw, kAx, kAy, kAw, maxAccelX, maxAccelY, maxAccelW,
                maxBrakeX, maxBrakeY, latency, holds, pivotForward, pivotLeft, batterySag, twist, ahead, left, plain);
    }

    /** The same robot with plain wheels, when its weight is so many inches in front of the point that it turns around, see {@link #leads}. */
    public DriveModel withWeightAhead(double inches) {
        double most = FARTHEST * reach;
        return withWeight(0, Math.max(-most, Math.min(most, inches)) / reach, 0);
    }

    /** How many inches the weight of a robot with plain wheels is in front of the point that it turns around. */
    public double swings() {
        return swings;
    }

    /** About how many inches the rubber at both ends of a robot with plain wheels is away from its middle, or 0 if it only has some at one end. */
    double scrapesAt() {
        return scrapes ? scrubs / kAx * kVw / kVx / maxBrakeX : 0;
    }

    /** The same robot, with a battery that drops this far for each volt that the motors get. */
    public DriveModel withBatterySag(double sag) {
        return new DriveModel(kSx, kSy, kSw, kVx, kVy, kVw, kAx, kAy, kAw, maxAccelX, maxAccelY, maxAccelW,
                maxBrakeX, maxBrakeY, latency, holds, pivotForward, pivotLeft, sag, twist, weightAhead, weightLeft, plain);
    }

    /** The same robot with plain wheels instead of mecanum wheels. What its motors would do to the side no longer counts. */
    public DriveModel withPlainWheels() {
        return new DriveModel(kSx, kSx, kSw, kVx, kVx, kVw, kAx, kAx, kAw, maxAccelX, maxAccelY, maxAccelW,
                maxBrakeX, maxBrakeY, latency, holds, pivotForward, pivotLeft, batterySag, 0, weightAhead, weightLeft, true);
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
        if (leads == 0) return Math.max(0.5, (volts - kSw) / kVw);
        // The faster a robot with plain wheels turns, the harder its weight pulls it ahead. Its motors and its tires have to hold it back.
        double pulls = kAx * Math.abs(leads), left = Math.max(0, volts - kSw);
        double fastest = (Math.sqrt(kVw * kVw + 4 * pulls * left) - kVw) / (2 * pulls);
        return Math.max(0.5, Math.min(fastest, Math.sqrt(PULLED * maxBrakeX / Math.abs(leads))));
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
        double[] uneven = {twist, plain ? weightAhead * LoadFinder.MOST / FARTHEST : weightAhead, weightLeft};
        for (double v : uneven) if (!(Math.abs(v) <= LoadFinder.MOST)) return false;
        return latency < 0.25 && kSx < 6 && kSy < 8 && kSw < (plain ? 10 : 8);
    }
}
