package io.github.rejatkrishnan.lodestar.hardware;

import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.control.Drivetrain;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.Odometry;
import io.github.rejatkrishnan.lodestar.localization.TagCamera;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.plan.RobotWatcher;
import java.util.Properties;
import java.util.function.Supplier;

/** Makes the parts of a robot. One version talks to the real hubs and another to the simulator. */
public interface RobotHardware extends Devices {
    Clock clock();

    /** Called at the start of every loop, to read each hub once. */
    void beginLoop();

    Drivetrain drivetrain(String[] motorNames, boolean[] reversed);

    Odometry pinpoint(String name, OdometryPod pod, RobotCalibration calibration);

    Odometry twoWheels(String forward, String strafe, OdometryPod pod, RobotCalibration calibration);

    Odometry threeWheels(String left, String right, String strafe, OdometryPod pod, RobotCalibration calibration);

    TagCamera webcam(String name, CameraMount mount, TagMap map);

    TagCamera limelight(String name, CameraMount mount, TagMap map);

    /** A webcam that looks for other robots. */
    RobotWatcher robotWatcher(String name, CameraMount mount, double viewDegrees);

    /** Reads the battery on every loop instead of now and then. The auto-tuner needs this. */
    default void readVoltageOften(boolean often) {}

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
