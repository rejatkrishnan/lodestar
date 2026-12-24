package io.github.rejatkrishnan.lodestar.sim;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.localization.Odometry;
import io.github.rejatkrishnan.lodestar.localization.PodCalibration;
import java.util.Random;
import java.util.function.BooleanSupplier;

/**
 * A simulated goBILDA Pinpoint. It adds up its wheels and gyro a thousand times a second by itself, so its
 * position is exact, but the moment each reading was taken is not known exactly, and its speeds are noisy.
 * How much so was measured in the logs of a real robot.
 */
final class SimPinpoint implements Odometry {
    private final SimPods pods;
    private final Random random;
    private final SimConfig config;
    private final BooleanSupplier lost;
    private boolean failed;
    private PodCalibration calibration;

    /** How exactly the moment of a reading is known, in seconds. */
    double jitter = 0.0006;

    /** Noise of its speeds, in inches per second. */
    double speedNoise = 1.0;

    /** It smooths its speeds over so many seconds. They are about 1.4 ms old when they are read. */
    private static final double SMOOTHS = 0.0019;

    /** Seconds that its gyro takes to calibrate. */
    private static final double CALIBRATION = 0.25;

    /** It takes slower turns than this for noise, in radians per second, once it has seen nothing faster for a moment. */
    private static final double NOISE = Math.toRadians(0.45), MOMENT = 0.03;

    /** What its gyro counts too much, in radians per second, because the robot moved while it calibrated. */
    double error;

    private double calibrating, gyroBefore; // seconds left, and what the gyro said at the start

    private double x, y, h, vx, vy, w;
    private double forward, strafe, gyro, turning, awake;
    private double[] last;

    private Pose pose = Pose.ZERO;
    private Twist velocity = Twist.ZERO;
    private final RawPods raw = new RawPods();

    private final Pose movedMeanwhile;
    private boolean startedOver; // since the last reading

    /**
     * @param before the same Pinpoint in the last OpMode, or null
     * @param lost true while nothing can be read from it
     */
    SimPinpoint(SimPods pods, PodCalibration calibration, long seed, SimConfig config, SimPinpoint before, BooleanSupplier lost) {
        movedMeanwhile = before == null || before.startedOver ? null
                : new Pose(before.x, before.y, before.h).relativeTo(before.pose);
        this.pods = pods;
        this.config = config;
        this.lost = lost;
        this.calibration = calibration;
        random = new Random(seed);
        update();
    }

    /** What happens inside it. */
    void step(double dt) {
        double[] now = {pods.exactForward(), pods.exactStrafe(), pods.exactGyro()};
        if (calibrating > 0) {
            // It keeps saying the same until it is done.
            calibrating -= dt;
            if (calibrating <= 0) error = (gyroBefore - now[2]) / CALIBRATION;
        } else if (last != null) {
            double df = now[0] - last[0], ds = now[1] - last[1], turn = now[2] - last[2] + error * dt;
            turning += Math.min(1, dt / 0.005) * (turn / dt - turning);
            awake = Math.abs(turning) > NOISE ? MOMENT : awake - dt;
            // This hides a gyro that is a little wrong, as long as nothing shakes the robot.
            if (error != 0 && awake < 0) turn = 0;
            double k = Math.min(1, dt / SMOOTHS);
            forward += k * (df / dt - forward);
            strafe += k * (ds / dt - strafe);
            gyro += k * (turn / dt - gyro);
            double dx = (calibration.forwardReversed ? -df : df) + calibration.forwardLeft * turn;
            double dy = (calibration.strafeReversed ? -ds : ds) - calibration.strafeForward * turn;
            double c = Math.cos(h + turn / 2), s = Math.sin(h + turn / 2);
            double gx = dx * c - dy * s, gy = dx * s + dy * c;
            x += gx;
            y += gy;
            h += turn;
            vx += k * (gx / dt - vx);
            vy += k * (gy / dt - vy);
            w += k * (turn / dt - w);
        }
        last = now;
    }

    /** Counts from zero again. */
    void restart() {
        x = y = h = 0;
        last = null;
        startedOver = true;
    }

    @Override
    public boolean canCalibrateGyro() {
        return true;
    }

    @Override
    public void calibrateGyro() {
        calibrating = CALIBRATION;
        gyroBefore = pods.exactGyro();
    }

    @Override
    public boolean isCalibrating() {
        return calibrating > 0;
    }

    @Override
    public boolean readFailed() {
        return failed;
    }

    @Override
    public void update() {
        failed = lost.getAsBoolean();
        if (failed || calibrating > 0) return;
        startedOver = false;
        double early = random.nextGaussian() * jitter * config.sensorNoise;
        pose = new Pose(x + vx * early, y + vy * early, h + w * early);
        double noise = speedNoise * config.sensorNoise * Math.min(1, (Math.abs(vx) + Math.abs(vy) + 6 * Math.abs(w)) / 5);
        double nx = vx + noise * random.nextGaussian(), ny = vy + noise * random.nextGaussian();
        double c = Math.cos(h), s = Math.sin(h);
        velocity = new Twist(nx * c + ny * s, -nx * s + ny * c, w + noise * random.nextGaussian() / 40);
        raw.forward = pods.exactForward() + forward * early;
        raw.strafe = pods.exactStrafe() + strafe * early;
        raw.heading = pods.exactGyro() + gyro * early;
    }

    @Override
    public Pose pose() {
        return pose;
    }

    @Override
    public Pose movedMeanwhile() {
        return movedMeanwhile;
    }

    @Override
    public Twist velocity() {
        return velocity;
    }

    @Override
    public RawPods raw() {
        return raw;
    }

    @Override
    public void calibrate(PodCalibration newCalibration) {
        calibration = newCalibration;
        x = y = h = vx = vy = w = calibrating = error = 0;
        update();
    }
}
