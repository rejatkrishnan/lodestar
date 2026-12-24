package io.github.rejatkrishnan.lodestar.localization;

import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import java.util.function.DoubleSupplier;

/**
 * Works out how the robot moves from the encoders of its four drive motors and a gyro, for robots without odometry wheels.
 *
 * <p>Drive wheels push the robot, so they always slip a little, and most when it slides to the side. Auto Tune finds out how much they
 * slip as a rule. What changes from one moment to the next stays, so this is less exact than wheels that only roll along.
 *
 * <p>An encoder stops counting when its cable comes off. Then the robot would seem to drive only three quarters as far as it does. But
 * the wheel on the other end of the diagonal rolls alike, so that one stands in for it.
 */
public final class DriveWheelOdometry implements Odometry {
    /** An encoder has failed when it should have counted for so many inches and has not. */
    private static final double SILENT = 2.5;

    /** What it missed until then comes back little by little: this share of the rest with each reading. */
    private static final double COMES_BACK = 0.05;

    private static final String[] NAMES = {"front left", "front right", "back left", "back right"};

    private final DoubleSupplier[] encoders;
    private final DoubleSupplier gyro;
    private final Clock clock;
    private final WheelOdometry odometry; // which takes the robot for one with two odometry wheels in its middle
    private DriveWheels wheels;
    private final RawPods raw = new RawPods();

    private double readAt, heading, headingWas = Double.NaN;
    private final double[] ticks = new double[4], counted = new double[4]; // as read last, and at the last reading that was good
    private final double[] step = new double[4]; // between those two
    private final double[] should = new double[4]; // what an encoder that stood still should have counted in that step
    private final double[] missing = new double[4]; // the same since it counted last
    private final double[] madeUp = new double[4], owed = new double[4]; // what has been counted for it, and still has to be
    private final double[] all = new double[4];
    private final boolean[] failed = new boolean[4];

    /** @param encoders of the front left, front right, back left and back right motor, in ticks */
    public DriveWheelOdometry(DoubleSupplier[] encoders, DoubleSupplier gyro, PodCalibration calibration, Clock clock) {
        this.encoders = encoders;
        this.gyro = gyro;
        this.clock = clock;
        use(calibration);
        raw.ticks = new double[4];
        odometry = WheelOdometry.twoWheels(() -> wheels.ahead(all), () -> wheels.left(all), () -> heading, calibration, () -> readAt);
    }

    private void use(PodCalibration calibration) {
        wheels = calibration.driveWheels != null ? calibration.driveWheels : DriveWheels.untuned();
    }

    @Override
    public void calibrate(PodCalibration calibration) {
        use(calibration);
        odometry.calibrate(calibration);
    }

    @Override
    public void update() {
        readAt = clock.seconds();
        read();
        odometry.update();
        if (!odometry.readFailed()) believe();
    }

    private void read() {
        double now = 0, before = 0;
        for (int i = 0; i < 4; i++) {
            ticks[i] = encoders[i].getAsDouble();
            step[i] = ticks[i] - counted[i];
            now += Math.abs(ticks[i]);
            before += Math.abs(counted[i]);
        }
        heading = gyro.getAsDouble();
        // When a hub cannot be read, all of them suddenly say zero.
        boolean nothing = now == 0 && before > 8;
        double turned = Double.isNaN(headingWas) ? 0 : heading - headingWas;
        for (int i = 0; i < 4; i++) {
            // As long as an encoder has not failed, it may stand still when the one on the other end does.
            should[i] = step[i] == 0 && (failed[i] || step[3 - i] != 0) ? wheels.expected(i, step, turned) : 0;
            all[i] = nothing ? Double.NaN : ticks[i] + madeUp[i] + (failed[i] ? should[i] : 0) + COMES_BACK * owed[i];
        }
    }

    /** The last reading was good. */
    private void believe() {
        for (int i = 0; i < 4; i++) {
            madeUp[i] += COMES_BACK * owed[i];
            owed[i] -= COMES_BACK * owed[i];
            if (step[i] != 0) {
                failed[i] = false;
                missing[i] = 0;
            } else if (failed[i]) {
                madeUp[i] += should[i];
            } else {
                missing[i] += should[i];
                if (Math.abs(missing[i]) * wheels.ahead > SILENT) {
                    failed[i] = true;
                    owed[i] += missing[i];
                    missing[i] = 0;
                }
            }
            counted[i] = raw.ticks[i] = ticks[i];
        }
        headingWas = raw.heading = heading;
        raw.forward = wheels.leftSide(all);
        raw.strafe = wheels.left(all);
    }

    /** How far the robot has moved since the last {@link #update}, see {@link WheelOdometry#movedSince}. */
    public Pose movedSince() {
        read();
        return odometry.movedSince();
    }

    /** @param moved what {@link #movedSince} said of the same wheels in the last OpMode, or null */
    public DriveWheelOdometry after(Pose moved) {
        odometry.after(moved);
        return this;
    }

    @Override
    public Pose movedMeanwhile() {
        return odometry.movedMeanwhile();
    }

    @Override
    public boolean readFailed() {
        return odometry.readFailed();
    }

    @Override
    public String problem() {
        for (int i = 0; i < 4; i++) {
            if (failed[i]) {
                return "The encoder of the " + NAMES[i] + " drive motor has stopped counting. Lodestar goes on with the other three."
                        + " Check its cable.";
            }
        }
        return odometry.problem();
    }

    @Override
    public Pose pose() {
        return odometry.pose();
    }

    @Override
    public Twist velocity() {
        return odometry.velocity();
    }

    @Override
    public double driftPerInch() {
        return 0.12;
    }

    @Override
    public boolean needsSteadyGyro() {
        return true;
    }

    /** Here {@link Odometry.RawPods#forward} is how far the left side has rolled, so that turning on the spot shows, too. */
    @Override
    public RawPods raw() {
        return raw;
    }
}
