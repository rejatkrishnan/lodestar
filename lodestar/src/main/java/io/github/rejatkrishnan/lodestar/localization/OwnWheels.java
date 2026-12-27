package io.github.rejatkrishnan.lodestar.localization;

import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.hardware.Encoder;
import java.util.function.DoubleSupplier;

/**
 * Goes by the two wheels of a Pinpoint and by the Control Hub's gyro as long as the Pinpoint's own gyro is of no use.
 *
 * <p>When a Pinpoint has lost its power for a moment, for example because its cable is loose, its gyro calibrates as soon as the power is
 * back, although the robot drives. So it has to calibrate once more, and for that the robot has to stand still for about half a second. Its
 * wheels count all that time.
 */
public final class OwnWheels implements Odometry {
    /**
     * It knows which way a wheel counts once the robot has gone so many inches along it, and the wheel has counted as many, give or take
     * this share.
     */
    private static final double FAR = 1, ABOUT = 0.2;

    private final Odometry sensor;
    private final Wheel ahead, aside;
    private final DoubleSupplier gyro;
    private final Clock clock;
    private PodCalibration pods;

    private Pose before; // what the sensor said last
    private boolean failed, restarted;
    private Twist unseen;

    private WheelOdometry alone; // since the sensor has failed, or null
    private boolean counts; // whether it goes by the wheels alone

    /** One of its two wheels. */
    private static final class Wheel {
        private final Encoder encoder;
        private double counted, rolled, should;
        private int way; // 1 if it counts as the sensor goes, -1 if it counts backward, and 0 as long as nobody knows

        Wheel(Encoder encoder) {
            this.encoder = encoder;
        }

        void start() {
            counted = encoder.getAsDouble();
            rolled = should = 0;
        }

        /** The robot has gone this far along it since the last time. */
        void follow(double inches) {
            double now = encoder.getAsDouble();
            if (Double.isNaN(now - counted)) {
                start();
                return;
            }
            rolled += now - counted;
            should += inches;
            counted = now;
            if (Math.abs(should) < FAR) return;
            double share = rolled / should;
            way = Math.abs(share - 1) < ABOUT ? 1 : Math.abs(share + 1) < ABOUT ? -1 : 0;
            rolled = should = 0;
        }
    }

    private OwnWheels(Odometry sensor, Encoder[] wheels, DoubleSupplier gyro, PodCalibration pods, Clock clock) {
        this.sensor = sensor;
        ahead = new Wheel(wheels[0]);
        aside = new Wheel(wheels[1]);
        this.gyro = gyro;
        this.clock = clock;
        use(pods);
    }

    /**
     * The same sensor, which also goes on by its wheels alone if they can be read one by one.
     *
     * @param gyro the hub's own gyro: a heading in radians, NaN when it cannot be read, or null if there is none
     */
    public static Odometry of(Odometry sensor, DoubleSupplier gyro, PodCalibration pods, Clock clock) {
        Encoder[] wheels = sensor.wheels();
        return wheels == null || gyro == null ? sensor : new OwnWheels(sensor, wheels, gyro, pods, clock);
    }

    private void use(PodCalibration calibration) {
        pods = calibration;
        alone = null;
        counts = false;
        ahead.way = aside.way = 0;
        begin();
    }

    private void begin() {
        ahead.start();
        aside.start();
        before = sensor.pose();
    }

    @Override
    public void update() {
        sensor.update();
        failed = sensor.readFailed();
        restarted = sensor.restarted();
        unseen = failed ? null : sensor.unseen();
        if (failed) {
            if (ahead.way != 0 && aside.way != 0) goAlone();
        } else if (alone != null || restarted) {
            // If it went by the wheels, the robot has stood still since then, so it is where it was.
            restarted |= counts;
            alone = null;
            counts = false;
            begin();
        } else {
            follow();
        }
    }

    /** Looks which way its wheels count. */
    private void follow() {
        Pose next = sensor.pose();
        double turn = next.heading - before.heading, middle = before.heading + turn / 2, c = Math.cos(middle), s = Math.sin(middle);
        double dx = next.x - before.x, dy = next.y - before.y;
        ahead.follow(dx * c + dy * s - pods.forwardLeft * turn);
        aside.follow(dy * c - dx * s + pods.strafeForward * turn);
        before = next;
    }

    private void goAlone() {
        if (alone == null) {
            PodCalibration wheels = new PodCalibration(pods.forwardLeft, 0, pods.strafeForward, ahead.way < 0, false, aside.way < 0);
            alone = WheelOdometry.twoWheels(ahead.encoder, aside.encoder, gyro, wheels, clock);
        }
        if (Double.isNaN(ahead.encoder.getAsDouble() + aside.encoder.getAsDouble())) return; // asking the gyro takes time
        alone.update();
        failed = alone.readFailed();
        if (failed) return;
        restarted = !counts;
        unseen = alone.unseen();
        counts = true;
    }

    @Override
    public boolean readFailed() {
        return failed;
    }

    @Override
    public boolean restarted() {
        return restarted;
    }

    @Override
    public Twist unseen() {
        return unseen;
    }

    @Override
    public Pose pose() {
        return counts ? alone.pose() : sensor.pose();
    }

    @Override
    public Twist velocity() {
        return counts ? alone.velocity() : sensor.velocity();
    }

    @Override
    public Twist unchecked() {
        return counts ? alone.unchecked() : sensor.unchecked();
    }

    @Override
    public RawPods raw() {
        return counts ? alone.raw() : sensor.raw();
    }

    /** What the sensor's own gyro does meanwhile keeps nobody waiting. */
    @Override
    public boolean isCalibrating() {
        return alone == null && sensor.isCalibrating();
    }

    @Override
    public void calibrateGyro() {
        sensor.calibrateGyro();
    }

    @Override
    public boolean canCalibrateGyro() {
        return sensor.canCalibrateGyro();
    }

    @Override
    public boolean needsSteadyGyro() {
        return sensor.needsSteadyGyro();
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
        return counts ? alone.blur() : sensor.blur();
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
    public Pose movedMeanwhile() {
        return sensor.movedMeanwhile();
    }

    @Override
    public String problem() {
        return sensor.problem();
    }

    @Override
    public void calibrate(PodCalibration calibration) {
        sensor.calibrate(calibration);
        use(calibration);
    }
}
