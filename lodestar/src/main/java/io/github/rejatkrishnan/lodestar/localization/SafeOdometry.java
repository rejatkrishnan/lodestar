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
    private Twist speed = Twist.ZERO; // the last one that was a number
    private double readAt;
    private boolean failed, restarted;
    private boolean nonsense; // it has said NaN, which is not a number. Only a sensor of the team's own does that

    public SafeOdometry(Odometry sensor, Clock clock) {
        this.sensor = sensor;
        this.clock = clock;
        begin();
    }

    private void begin() {
        sensed = pose = sensor.pose();
        if (!pose.isFinite()) pose = Pose.ZERO;
        readAt = clock.seconds();
    }

    @Override
    public void update() {
        boolean calibrating = sensor.isCalibrating();
        sensor.update();
        double now = clock.seconds();
        restarted = false;
        failed = sensor.readFailed();
        if (failed) {
            check.nothing();
            return;
        }
        Pose next = sensor.pose();
        if (!next.isFinite() || !sensor.velocity().isFinite()) {
            failed = nonsense = true;
            check.nothing();
            return;
        }
        restarted = sensor.restarted();
        if (calibrating || restarted || !sensed.isFinite()) {
            // The robot stands still while its gyro calibrates, whatever the sensor says when it is done.
            check.nothing();
            sensed = next;
            readAt = now;
            return;
        }
        double dx = next.x - sensed.x, dy = next.y - sensed.y;
        JumpCheck.Step step = check.judge(now, readAt, dx, dy, 0, next.heading - sensed.heading);
        failed = step == JumpCheck.Step.WRONG;
        if (failed) return;
        restarted = step == JumpCheck.Step.RESTARTED;
        if (!restarted) {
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
    public String problem() {
        String its = sensor.problem();
        return its != null || !nonsense ? its : "The odometry says something that is not a number (NaN). Look for a division by zero in its code.";
    }

    @Override
    public boolean restarted() {
        return restarted;
    }

    @Override
    public Twist unseen() {
        return failed ? null : sensor.unseen();
    }

    @Override
    public boolean needsSteadyGyro() {
        return sensor.needsSteadyGyro();
    }

    @Override
    public boolean canCalibrateGyro() {
        return sensor.canCalibrateGyro();
    }

    @Override
    public void calibrateGyro() {
        sensor.calibrateGyro();
    }

    @Override
    public boolean isCalibrating() {
        return sensor.isCalibrating();
    }

    @Override
    public Pose pose() {
        return pose;
    }

    @Override
    public Pose movedMeanwhile() {
        return sensor.movedMeanwhile();
    }

    @Override
    public Twist velocity() {
        Twist now = sensor.velocity();
        if (now.isFinite()) speed = now;
        return speed;
    }

    @Override
    public Twist unchecked() {
        return sensor.unchecked();
    }

    @Override
    public RawPods raw() {
        return sensor.raw();
    }

    @Override
    public boolean hidesGyroErrors() {
        return sensor.hidesGyroErrors();
    }

    @Override
    public double flickers() {
        return sensor.flickers();
    }

    @Override
    public double blur() {
        return sensor.blur();
    }

    @Override
    public double driftPerInch() {
        return sensor.driftPerInch();
    }

    @Override
    public boolean usesDriveWheels() {
        return sensor.usesDriveWheels();
    }

    @Override
    public void pushed(double[] powers) {
        sensor.pushed(powers);
    }

    @Override
    public void calibrate(PodCalibration calibration) {
        sensor.calibrate(calibration);
        begin();
    }
}
