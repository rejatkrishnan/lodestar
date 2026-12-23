package io.github.rejatkrishnan.lodestar.hardware;

import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.control.Drivetrain;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.Odometry;
import io.github.rejatkrishnan.lodestar.localization.TagCamera;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import java.util.Properties;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/** Makes the parts of a robot. One version talks to the real hubs and another to the simulator. */
public interface RobotHardware extends Devices {
    /** Called at the start of every loop, to read each hub once. */
    void beginLoop();

    Drivetrain drivetrain(String[] motorNames, boolean[] reversed);

    Odometry pinpoint(String name, OdometryPod pod, RobotCalibration calibration);

    Odometry twoWheels(String forward, String strafe, OdometryPod pod, RobotCalibration calibration);

    Odometry threeWheels(String left, String right, String strafe, OdometryPod pod, RobotCalibration calibration);

    TagCamera webcam(String name, CameraMount mount, TagMap map);

    TagCamera limelight(String name, CameraMount mount, TagMap map);

    /** Reads the battery on every loop instead of now and then. The auto-tuner needs this. */
    default void readVoltageOften(boolean often) {}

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

    /** Keeps what happened during a run, as a table. The text is only asked for if it will be kept. */
    default void saveLog(String kind, Supplier<String> table) {}

    default boolean isSimulated() {
        return false;
    }

    /** Where a simulated robot really is, or null on a real one. */
    default Pose truePose() {
        return null;
    }
}
