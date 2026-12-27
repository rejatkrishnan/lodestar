package io.github.rejatkrishnan.lodestar.localization;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;

/**
 * Makes up for a gyro that counts a little too much or too little. An error of 0.2% is 7 degrees after ten
 * turns, and every movement after that goes in a slightly wrong direction.
 */
public final class HeadingCorrection implements Odometry {
    private final Odometry sensor;
    private double scale;
    private Pose sensed; // what the sensor says
    private Pose pose; // the same movements, turned by the corrected heading

    /** @param scale how far the robot really turns for each degree the sensor counts */
    public HeadingCorrection(Odometry sensor, double scale) {
        this.sensor = sensor;
        this.scale = scale;
        sensed = pose = sensor.pose();
    }

    /** Changes the correction from now on. */
    public void setScale(double newScale) {
        scale = newScale;
    }

    @Override
    public boolean readFailed() {
        return sensor.readFailed();
    }

    @Override
    public boolean restarted() {
        return sensor.restarted();
    }

    @Override
    public Twist unseen() {
        Twist unseen = sensor.unseen();
        return unseen == null ? null : scaled(unseen);
    }

    @Override
    public String problem() {
        return sensor.problem();
    }

    @Override
    public void placed() {
        sensor.placed();
    }

    @Override
    public void update() {
        sensor.update();
        Pose now = sensor.pose();
        if (scale == 1 && pose == sensed) {
            sensed = pose = now;
            return;
        }
        double before = pose.heading - sensed.heading;
        double after = before + (scale - 1) * (now.heading - sensed.heading);
        double c = Math.cos((before + after) / 2), s = Math.sin((before + after) / 2);
        double dx = now.x - sensed.x, dy = now.y - sensed.y;
        pose = new Pose(pose.x + dx * c - dy * s, pose.y + dx * s + dy * c, now.heading + after);
        sensed = now;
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
        return scaled(sensor.velocity());
    }

    @Override
    public Twist unchecked() {
        return scaled(sensor.unchecked());
    }

    private Twist scaled(Twist v) {
        return scale == 1 ? v : new Twist(v.vx, v.vy, v.omega * scale);
    }

    /** As the sensor counts, because the odometry wheels' places were measured against that too. */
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
    public void doubtWheels(boolean doubtful) {
        sensor.doubtWheels(doubtful);
    }

    @Override
    public void calibrate(PodCalibration calibration) {
        sensor.calibrate(calibration);
        sensed = pose = sensor.pose();
    }
}
