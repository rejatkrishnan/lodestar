package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.robotcore.hardware.IMU;
import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.hardware.Level;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngularVelocity;
import org.firstinspires.ftc.robotcore.external.navigation.Quaternion;

/**
 * Tells from the Control Hub's IMU how far the robot leans, however the hub is mounted.
 *
 * <p>While the robot stands still, the IMU knows which way is up. A hard push feels just like a tilt to it, so from
 * then on only the gyro counts: up stays where it is, and the gyro says how the hub turns around it.
 */
final class HubLevel implements Level {
    private final IMU imu;
    private final Clock clock;
    private double[] start = {0, 0, 1}, up = start; // which way is up, as the hub sees it
    private double readAt;

    HubLevel(IMU imu, Clock clock) {
        this.imu = imu;
        this.clock = clock;
    }

    @Override
    public void reset() {
        for (int tries = 0; tries < 5; tries++) {
            Quaternion q = imu.getRobotOrientationAsQuaternion();
            if (HubGyro.failed(q)) continue;
            start = new double[] {
                2 * (q.x * q.z - q.w * q.y), 2 * (q.y * q.z + q.w * q.x), 1 - 2 * (q.x * q.x + q.y * q.y)
            };
            break;
        }
        up = start;
        readAt = clock.seconds();
    }

    @Override
    public double lean() {
        AngularVelocity turning = imu.getRobotAngularVelocity(AngleUnit.RADIANS);
        double now = clock.seconds(), dt = now - readAt;
        readAt = now;
        double[] turn = {turning.xRotationRate * dt, turning.yRotationRate * dt, turning.zRotationRate * dt};
        double[] step = cross(up, turn);
        double x = up[0] + step[0], y = up[1] + step[1], z = up[2] + step[2], size = Math.sqrt(x * x + y * y + z * z);
        up = new double[] {x / size, y / size, z / size};
        double[] between = cross(start, up);
        double sine = Math.sqrt(between[0] * between[0] + between[1] * between[1] + between[2] * between[2]);
        return Math.toDegrees(Math.atan2(sine, start[0] * up[0] + start[1] * up[1] + start[2] * up[2]));
    }

    private static double[] cross(double[] a, double[] b) {
        return new double[] {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
    }
}
