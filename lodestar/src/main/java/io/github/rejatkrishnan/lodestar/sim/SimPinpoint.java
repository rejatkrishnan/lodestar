package io.github.rejatkrishnan.lodestar.sim;

import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.hardware.Encoder;
import io.github.rejatkrishnan.lodestar.hardware.Hub;
import io.github.rejatkrishnan.lodestar.localization.Odometry;
import io.github.rejatkrishnan.lodestar.localization.PodCalibration;
import java.util.Random;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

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

    /** It is new after a power cut. Then the robot has to stand still for so many seconds before its gyro calibrates again. */
    private static final double STILL = 0.01, STILL_FOR = 0.15;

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

    private boolean silent, isNew, calibratedAgain, restarted;
    private double stoodFor, stillForward, stillStrafe;
    private int powerCuts, noticed;
    private Hub hub; // that it is plugged into, or null
    private Clock clock;
    private double workedAt = Double.NaN;
    private boolean byItself; // it was without power, and that was not because of its hub
    private final Wheel aheadWheel = new Wheel(() -> raw.forward), asideWheel = new Wheel(() -> raw.strafe);

    /** One of its two wheels. As soon as it has power and its gyro has calibrated for the first time, it counts them. */
    private final class Wheel implements Encoder {
        private final DoubleSupplier rolled;
        private double zero;

        Wheel(DoubleSupplier rolled) {
            this.rolled = rolled;
        }

        @Override
        public double getAsDouble() {
            return silent || calibrating > 0 ? Double.NaN : rolled.getAsDouble() - zero;
        }

        @Override
        public int restarts() {
            return powerCuts;
        }
    }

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

    /** Says which hub it is plugged into. */
    SimPinpoint at(Hub itsHub, Clock itsClock) {
        hub = itsHub;
        clock = itsClock;
        return this;
    }

    /** What happens inside it. */
    void step(double dt) {
        double[] now = {pods.exactForward(), pods.exactStrafe(), pods.exactGyro()};
        stoodFor += dt;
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

    /** Its hub was without power. Lodestar notices that with a real one, sets it up again, and waits until its gyro has calibrated. */
    void losePower() {
        restart();
        calibrateGyro(); // it does that by itself, although the robot may move
        aheadWheel.zero = pods.exactForward();
        asideWheel.zero = pods.exactStrafe();
        powerCuts++;
        isNew = true;
        calibratedAgain = false;
        stoodFor = 0;
    }

    private boolean isReadyAgain() {
        double rolled = Math.abs(pods.exactForward() - stillForward), aside = Math.abs(pods.exactStrafe() - stillStrafe);
        if (rolled > STILL || aside > STILL) {
            stillForward = pods.exactForward();
            stillStrafe = pods.exactStrafe();
            stoodFor = 0;
            calibratedAgain = false;
        } else if (!calibratedAgain && stoodFor > STILL_FOR) {
            calibrateGyro();
            calibratedAgain = true;
        }
        return calibratedAgain && !isCalibrating();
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

    /** Not when it does that by itself, because its power is back. */
    @Override
    public boolean isCalibrating() {
        return calibrating > 0 && (!isNew || calibratedAgain);
    }

    @Override
    public boolean readFailed() {
        return failed;
    }

    @Override
    public Encoder[] wheels() {
        return new Encoder[] {aheadWheel, asideWheel};
    }

    @Override
    public boolean restarted() {
        return restarted;
    }

    @Override
    public String problem() {
        return byItself ? String.format(LOST_POWER, "Pinpoint") : null;
    }

    @Override
    public void update() {
        silent = lost.getAsBoolean();
        if (!silent && noticed < powerCuts) {
            noticed = powerCuts;
            byItself = hub == null || !hub.tookPowerFromSensor(workedAt);
        }
        failed = silent || isNew && !isReadyAgain();
        restarted = isNew && !failed;
        if (restarted) isNew = false;
        if (silent || calibrating > 0) return;
        double early = random.nextGaussian() * jitter * config.sensorNoise;
        raw.forward = pods.exactForward() + forward * early;
        raw.strafe = pods.exactStrafe() + strafe * early;
        raw.heading = pods.exactGyro() + gyro * early;
        if (failed) return;
        if (clock != null) workedAt = clock.seconds();
        startedOver = false;
        pose = new Pose(x + vx * early, y + vy * early, h + w * early);
        double noise = speedNoise * config.sensorNoise * Math.min(1, (Math.abs(vx) + Math.abs(vy) + 6 * Math.abs(w)) / 5);
        double nx = vx + noise * random.nextGaussian(), ny = vy + noise * random.nextGaussian();
        double c = Math.cos(h), s = Math.sin(h);
        velocity = new Twist(nx * c + ny * s, -nx * s + ny * c, w + noise * random.nextGaussian() / 40);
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
