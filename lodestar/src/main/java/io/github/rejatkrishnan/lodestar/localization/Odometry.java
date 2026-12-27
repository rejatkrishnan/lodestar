package io.github.rejatkrishnan.lodestar.localization;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.hardware.Encoder;

/**
 * Tracks motion from odometry wheels. The pose it reports starts wherever it likes and never jumps;
 * {@link PoseEstimator} turns it into a field position.
 *
 * <p>Ready-made versions exist for a goBILDA Pinpoint, for a SparkFun OTOS, for two wheels plus the hub's gyro and for three
 * wheels. Implement this interface to use a different sensor.
 */
public interface Odometry {
    /** Part of what the drivers hear when the robot had to guess where it went. */
    String MAY_BE_OFF = ", so the robot may be a few inches off from now on";

    /** What a sensor says after its power was gone. Give it its name. */
    String LOST_POWER = "The %s lost its power for a moment" + MAY_BE_OFF + ". Check the %1$s's cable.";

    /** Reads the sensors once. Called at the start of every loop. */
    void update();

    /**
     * True when the last {@link #update} got no usable reading, for example because of a loose cable. The pose and the
     * velocity are then still the ones from before, and the robot goes by what its motors have done since.
     */
    default boolean readFailed() {
        return false;
    }

    /**
     * True when the last {@link #update} found that the sensor has started again, for example after a power cut. What it
     * says from now on has nothing to do with what it said before. The robot then carries on from where it was.
     */
    default boolean restarted() {
        return false;
    }

    /**
     * What the last {@link #update} knows about a time without readings that has just ended, if the robot may have gone a long way in that
     * time. It says how far the robot went ahead and to the left, as it sees that itself, and how far it turned, in inches and radians.
     * NaN stands for what the sensor does not know. The robot then works out the way by what its motors did. Null in all other loops.
     */
    default Twist unseen() {
        return null;
    }

    /**
     * How often it has stopped counting for a while, so that the robot had to find out in another way where it went. Whatever somebody
     * measures with it in the meantime is wrong.
     */
    default int gaps() {
        return 0;
    }

    /**
     * What is wrong with a part of the sensor that the rest makes up for, in a sentence or two for the drivers. Null when
     * all is well.
     */
    default String problem() {
        return null;
    }

    /** Position since start-up, in inches and radians. */
    Pose pose();

    /**
     * How far the robot has moved between the last OpMode and this one, seen from where it was then. A Pinpoint counts on in
     * between, and so does a hub. Null if this sensor cannot tell.
     */
    default Pose movedMeanwhile() {
        return null;
    }

    /**
     * True while something else counts in place of a sensor that does not answer. The robot's position has moved on without that sensor then, so
     * what it says later about all of its way would count a part of it twice.
     */
    default boolean isReplaced() {
        return false;
    }

    /** Velocity in the robot frame: forward, left, counter-clockwise. */
    Twist velocity();

    /**
     * By what share of itself the {@link #velocity} may be wrong, such as 0.05. That is so when somebody works it out from two readings of a
     * wheel and does not know exactly how much time was between them. A sensor that measures its speed by itself says 0.
     */
    default double blur() {
        return 0;
    }

    /**
     * The velocity if every odometry wheel rolls along with the robot, whether that seems to be so or not. Null while the odometry does not
     * answer.
     */
    default Twist unchecked() {
        return velocity();
    }

    /** Says that every odometry wheel has rolled along with the robot all the time, although one of them seemed to have stopped. */
    default void rollsAfterAll() {}

    /** True if it notices by itself when an odometry wheel no longer rolls along with the robot. */
    default boolean noticesStuckWheels() {
        return false;
    }

    /** True while it looks as if one of its wheels no longer rolled along with the robot, but not for sure yet. */
    default boolean seemsStuck() {
        return false;
    }

    /**
     * Says that these odometry wheels do not roll along with the robot, and how far it has moved ahead and to the left without them, as it
     * faces now. False if there is nothing that could count in their place.
     */
    default boolean goesWithout(boolean forward, boolean sideways, double missedAhead, double missedLeft) {
        return false;
    }

    /** The raw wheel readings the auto-tuner needs, or null if this sensor has none. */
    default RawPods raw() {
        return null;
    }

    /**
     * The odometry wheels of a sensor that has a gyro of its own, if they can be read one by one as well: how far the wheels for ahead and
     * for sideways have rolled, in inches, as their encoders count it. They say NaN while nobody knows. Null if it has no such wheels.
     */
    default Encoder[] wheels() {
        return null;
    }

    /** How far off the position is after an inch, in inches. After 100 inches it is ten times as much. */
    default double driftPerInch() {
        return 0.03;
    }

    /** True while this counts how far the drive wheels turn, which slip when they push hard. */
    default boolean usesDriveWheels() {
        return false;
    }

    /**
     * Says how hard the drive motors have pushed since the last {@link #update}, from -1 to 1: front left, front right, back left, back
     * right. A sensor that looks at these motors can then tell whether each of its encoders belongs to the right one.
     */
    default void pushed(double[] powers) {}

    /**
     * Says whether an odometry wheel may have stopped rolling along with the robot. As long as that is so, the robot may move although
     * these wheels stand still.
     */
    default void doubtWheels(boolean doubtful) {}

    /** Says whether the robot pushes against a wall on purpose. Its drive wheels may spin then although it stands. */
    default void pushesAgainstWall(boolean pushes) {}

    /** Uses new wheel positions and directions straight away. */
    default void calibrate(PodCalibration calibration) {}

    /**
     * True if the heading comes from a gyro alone. Lodestar then looks at the wheels in {@link #raw}, which must be ready
     * at any time, to see at every stop how quickly the gyro creeps.
     */
    default boolean needsSteadyGyro() {
        return canCalibrateGyro();
    }

    /**
     * True if {@link #calibrateGyro} does something, as on a Pinpoint. A gyro that looks after itself, like the one in
     * the hub, says false.
     */
    default boolean canCalibrateGyro() {
        return false;
    }

    /**
     * Starts to measure again what the gyro says while the robot stands still. This returns right away, but the robot
     * must not move before {@link #isCalibrating} is false again. The position and the heading stay as they are.
     */
    default void calibrateGyro() {}

    /** True while the gyro calibrates. */
    default boolean isCalibrating() {
        return false;
    }

    /**
     * True if the heading stands perfectly still while the robot does, even if the gyro is a little wrong, as on a Pinpoint. That only
     * shows once the robot moves or trembles. Other headings creep all the time then.
     */
    default boolean hidesGyroErrors() {
        return canCalibrateGyro();
    }

    /** How far the wheels in {@link #raw} may seem to roll back and forth while the robot stands still, in inches. */
    default double flickers() {
        return 0;
    }

    /**
     * Says that somebody has just set or corrected the robot's position, such as a camera. If the sensor finds out later
     * that it was wrong before this moment, it must not make up for that a second time.
     */
    default void placed() {}

    /** Odometry wheel readings before any direction or offset is applied. */
    final class RawPods {
        /** Forward wheel (or the left one of two), inches rolled as the encoder counts it. */
        public double forward;

        /** The right one of two forward wheels, or NaN when there is only one. */
        public double forwardRight = Double.NaN;

        /** Sideways wheel, inches rolled as the encoder counts it. */
        public double strafe;

        /** Continuous counter-clockwise heading from a gyro, radians. */
        public double heading;

        /**
         * Only for a robot that has nothing but its drive wheels: what the encoders of the front left, front right, back left and back
         * right motor count, in ticks. Otherwise null.
         */
        public double[] ticks;

        /**
         * True if there are no wheels, but one sensor that looks at the floor. {@link #forward} and {@link #strafe} are then how far it has
         * moved along its own two axes, the second one to the left of the first. Nobody has to know which way they point.
         */
        public boolean optical;
    }
}
