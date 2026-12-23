package io.github.rejatkrishnan.lodestar.localization;

import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;

/**
 * Makes sure that a bad reading never moves the robot. It leaves out readings that no robot could have caused, and
 * when a sensor starts again from zero, it carries on from where the robot was.
 */
public final class SafeOdometry implements Odometry {
    private final Odometry sensor;
    private final Clock clock;
    private final JumpCheck check = new JumpCheck();
    private Pose sensed; // what the sensor said last
    private Pose pose; // the same movements, joined up
    private double readAt;
    private boolean failed;

    public SafeOdometry(Odometry sensor, Clock clock) {
        this.sensor = sensor;
        this.clock = clock;
        sensed = pose = sensor.pose();
        readAt = clock.seconds();
    }

    @Override
    public void update() {
        sensor.update();
        double now = clock.seconds();
        failed = sensor.readFailed();
        if (failed) {
            check.nothing();
            return;
        }
        Pose next = sensor.pose();
        double dx = next.x - sensed.x, dy = next.y - sensed.y;
        JumpCheck.Step step = check.judge(now, readAt, dx, dy, 0, next.heading - sensed.heading);
        failed = step == JumpCheck.Step.WRONG;
        if (failed) return;
        if (step == JumpCheck.Step.REAL) {
            if (pose == sensed) {
                pose = next;
            } else {
                double turned = pose.heading - sensed.heading, c = Math.cos(turned), s = Math.sin(turned);
                pose = new Pose(pose.x + dx * c - dy * s, pose.y + dx * s + dy * c, next.heading + turned);
            }
        }
        sensed = next;
        readAt = now;
    }

    @Override
    public boolean readFailed() {
        return failed;
    }

    @Override
    public Pose pose() {
        return pose;
    }

    @Override
    public Twist velocity() {
        return sensor.velocity();
    }

    @Override
    public RawPods raw() {
        return sensor.raw();
    }

    @Override
    public void calibrate(PodCalibration calibration) {
        sensor.calibrate(calibration);
        sensed = pose = sensor.pose();
        readAt = clock.seconds();
    }
}
