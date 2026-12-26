package io.github.rejatkrishnan.lodestar.hardware;

import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.control.Drivetrain;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.Odometry;
import io.github.rejatkrishnan.lodestar.localization.TagCamera;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import java.io.File;
import java.util.Properties;
import java.util.function.DoubleSupplier;

/** Makes the parts of a robot. One version talks to the real hubs and another to the simulator. */
public interface RobotHardware extends Devices {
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

    /** Loads the saved calibration, or returns null if there is none. */
    RobotCalibration loadCalibration();

    void saveCalibration(RobotCalibration calibration);

    /** Numbers that were changed on the dashboard and saved, or null. */
    default Properties loadValues() {
        return null;
    }

    /** Keeps numbers changed on the dashboard for the next time. */
    default void saveValues(Properties values) {}

    /** Shows a warning to the drivers. */
    default void warn(String message) {}

    /** Takes back every {@link #warn}. */
    default void clearWarnings() {}

    /** Where to keep what happens during a run, or null if nobody wants to know. */
    default Logs logs() {
        return null;
    }

    /** The team's code, or null if the robot does not have it. */
    default CodeFiles code() {
        return null;
    }

    /** The folder with the libraries that a team has uploaded with OnBot Java, or null if there is none. */
    default File uploads() {
        return null;
    }

    default boolean isSimulated() {
        return false;
    }

    /** Where a simulated robot really is, or null on a real one. */
    default Pose truePose() {
        return null;
    }
}
