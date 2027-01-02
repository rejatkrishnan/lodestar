package io.github.rejatkrishnan.lodestar.hardware;

import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.control.Drivetrain;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.Odometry;
import io.github.rejatkrishnan.lodestar.localization.TagCamera;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.plan.Solid;
import java.util.Collections;
import java.util.List;
import java.util.function.DoubleSupplier;

/** Makes the parts of a robot. One version talks to the real hubs and another to the simulator. */
public interface RobotHardware extends Devices, Storage {
    /** Called at the start of every loop, to read each hub once. */
    void beginLoop();

    Drivetrain drivetrain(String[] motorNames, boolean[] reversed);

    Odometry pinpoint(String name, OdometryPod pod, RobotCalibration calibration);

    Odometry twoWheels(String forward, String strafe, OdometryPod pod, RobotCalibration calibration);

    Odometry threeWheels(String left, String right, String strafe, OdometryPod pod, RobotCalibration calibration);

    default Odometry otos(String name, RobotCalibration calibration) {
        throw new UnsupportedOperationException("This hardware has no SparkFun OTOS.");
    }

    /** @param motors the drive motors: front left, front right, back left, back right */
    default Odometry driveEncoders(String[] motors, RobotCalibration calibration) {
        throw new UnsupportedOperationException("This hardware cannot count how far the drive wheels turn.");
    }

    /**
     * What the encoders of the drive motors count, in ticks. They all say 0 or NaN when they cannot be read. Null if this hardware cannot
     * tell. If they are {@link Encoder}s, they also say when they begin to count from zero again.
     *
     * @param motors front left, front right, back left, back right
     */
    default DoubleSupplier[] driveTicks(String[] motors) {
        return null;
    }

    TagCamera webcam(String name, CameraMount mount, TagMap map);

    TagCamera limelight(String name, CameraMount mount, TagMap map);

    /**
     * The hub's own gyro: a heading in radians that counts on past a half turn, or NaN when it does not answer. Null if
     * there is none.
     */
    default DoubleSupplier gyro() {
        return null;
    }

    /** Watches how far the robot leans, or null if it has no sensor for that. */
    default Level level() {
        return null;
    }

    /** Shows a warning to the drivers. */
    default void warn(String message) {}

    /** Takes back every {@link #warn}. */
    default void clearWarnings() {}

    default boolean isSimulated() {
        return false;
    }

    /** Where a simulated robot really is, or null on a real one. */
    default Pose truePose() {
        return null;
    }

    /**
     * On a simulated robot: 1 if the side-to-side odometry wheel counts up while the robot goes to its left, and -1 if it counts down then. On a real
     * one, nobody knows: 0.
     */
    default int countsToTheLeft() {
        return 0;
    }

    /** Where the other robots on a simulated field really are. */
    default List<Pose> trueOthers() {
        return Collections.emptyList();
    }

    /** The balls on a simulated field. */
    default List<Solid> trueBalls() {
        return Collections.emptyList();
    }
}
