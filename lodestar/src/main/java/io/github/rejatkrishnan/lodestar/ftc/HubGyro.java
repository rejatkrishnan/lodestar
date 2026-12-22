package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.IMU;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import java.util.function.DoubleSupplier;
import org.firstinspires.ftc.robotcore.external.navigation.Quaternion;

/**
 * Continuous heading from the Control Hub's gyro.
 *
 * <p>It measures the turn about the direction gravity points, so it works however the hub is mounted and
 * nobody has to describe the mounting.
 */
final class HubGyro implements DoubleSupplier {
    private final IMU imu;
    private Quaternion first;
    private double heading;

    HubGyro(IMU imu) {
        this.imu = imu;
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
    }

    @Override
    public double getAsDouble() {
        Quaternion q = imu.getRobotOrientationAsQuaternion();
        double size = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
        // A failed read comes back as "no rotation". Keep the last heading instead of jumping.
        boolean failed = size < 0.5 || (q.w == 1 && q.x == 0 && q.y == 0 && q.z == 0);
        if (failed) return heading;
        if (first == null) first = q;
        // The turn since the start is q times the inverse of the first reading; keep its part about vertical.
        double w = q.w * first.w + q.x * first.x + q.y * first.y + q.z * first.z;
        double z = -q.w * first.z - q.x * first.y + q.y * first.x + q.z * first.w;
        heading = Angles.unwrap(2 * Math.atan2(z, w), heading);
        return heading;
    }
}
