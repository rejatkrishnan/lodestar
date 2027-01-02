package io.github.rejatkrishnan.lodestar.sim;

import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.OtosIO;
import java.util.Random;
import java.util.function.BooleanSupplier;

/**
 * A simulated SparkFun OTOS. It adds up by itself how far the floor moves under it and how it turns, some 400 times a second. It counts
 * inches that are a little too long or too short, it does not know which way it is mounted, and its gyro creeps a little.
 */
public final class SimOtos implements OtosIO {
    /** It tells where it is in steps, each of so many inches or radians, and how fast it moves in steps of so many of them in a second. */
    private static final double INCHES = 10 / 0.0254 / 32768, RADIANS = Math.PI / 32768;
    private static final double SPEED = 5 / 0.0254 / 32768, TURNING = Math.toRadians(2000) / 32768;

    /** Seconds from one of its results to the next, and seconds that it takes to calibrate. */
    private static final double CYCLE = 0.0024, CALIBRATION = 0.612;

    /** The noise of its speeds lasts for about so many seconds. */
    private static final double RUSTLES = 0.008;

    /** Without the floor it seems to speed up like this, in in/s^2, because its accelerometer is not exact and never quite level. */
    private static final double TILT = 5;

    private final MecanumSim sim;
    private final SimPods pods;
    private final BooleanSupplier lost;
    private final Random random;

    /** Where it sits, in inches from the middle of the robot, and how far it is turned to the left from the robot's front, in radians. */
    public double forward = 2.1, left = -3.4, angle = Math.toRadians(-88.5);

    /** Its inches are off by this share: with 0.03 it counts 3 percent too much. The same for its turns. */
    public double scaleError = 0.03, gyroScale = 0.004;

    /** Random error of its position, in inches per square root of an inch. */
    public double slip = 0.01;

    /** How noisy its speeds are, in inches and in radians per second, and how many seconds late they are. */
    public double speedNoise = 0.4, gyroNoise = Math.toRadians(0.08), late = 0.003;

    /** How quickly its heading creeps after it has calibrated on a robot that stands still, in radians per second. */
    public double drift = Math.toRadians(0.012);

    private double error; // what its gyro counts too much, in radians per second

    private double x, y, h, vx, vy, w; // what it has worked out
    private double outX, outY, outH, outVx, outVy, outW; // what it says
    private double noiseX, noiseY, sinceOut;
    private double calibrating, calibratedTurn; // seconds left, and how far the robot has turned since it began
    private double darkUntil = -1, slideX, slideY;
    private Pose last;
    private double trembled;

    SimOtos(MecanumSim sim, SimPods pods, long seed, BooleanSupplier lost) {
        this.sim = sim;
        this.pods = pods;
        this.lost = lost;
        random = new Random(seed);
        last = sim.truePose();
    }

    /** Somebody has put the robot somewhere else. */
    void replaced() {
        last = sim.truePose();
    }

    /** Somebody has lifted the robot and turned it. This sensor has not seen the floor. */
    void carried() {
        h += Angles.wrap(sim.truePose().heading - last.heading) * (1 + gyroScale);
        replaced();
    }

    /** What happens inside it. */
    void step(double dt) {
        Pose now = sim.truePose();
        double turn = now.heading - last.heading, middle = last.heading + turn / 2, c = Math.cos(middle), s = Math.sin(middle);
        double gx = now.x - last.x, gy = now.y - last.y;
        double ahead = gx * c + gy * s - left * turn, aside = gy * c - gx * s + forward * turn;
        last = now;
        double trembles = pods.trembled() - trembled;
        trembled += trembles;
        if (calibrating > 0) {
            calibratedTurn += turn + trembles;
            calibrating -= dt;
            if (calibrating <= 0) error = creeps() - calibratedTurn / CALIBRATION;
        }

        double noise = sim.config.sensorNoise, ca = Math.cos(angle), sa = Math.sin(angle);
        double a = ahead * ca + aside * sa, b = aside * ca - ahead * sa;
        double scale = 1 + scaleError;
        if (sim.seconds() < darkUntil) {
            slideX += TILT * dt;
            slideY -= 0.5 * TILT * dt;
            scale = 1;
        } else {
            slideX = slideY = 0;
        }
        a = a * scale + slideX * dt + slip * noise * Math.sqrt(Math.abs(a)) * random.nextGaussian();
        b = b * scale + slideY * dt + slip * noise * Math.sqrt(Math.abs(b)) * random.nextGaussian();
        double g = (turn + trembles) * (1 + gyroScale) + error * dt, ch = Math.cos(h + g / 2), sh = Math.sin(h + g / 2);
        double dx = a * ch - b * sh, dy = a * sh + b * ch, k = Math.min(1, dt / Math.max(late, dt));
        x += dx;
        y += dy;
        h += g;
        vx += k * (dx / dt - vx);
        vy += k * (dy / dt - vy);
        w += k * (g / dt - w);

        sinceOut += dt;
        if (sinceOut < CYCLE) return;
        sinceOut -= CYCLE;
        double keeps = Math.exp(-CYCLE / RUSTLES), fresh = Math.sqrt(1 - keeps * keeps) * speedNoise * noise;
        noiseX = keeps * noiseX + fresh * random.nextGaussian();
        noiseY = keeps * noiseY + fresh * random.nextGaussian();
        say();
    }

    private void say() {
        outX = steps(x, INCHES);
        outY = steps(y, INCHES);
        outH = steps(Angles.wrap(h), RADIANS);
        outVx = steps(vx + noiseX, SPEED);
        outVy = steps(vy + noiseY, SPEED);
        outW = steps(w + gyroNoise * sim.config.sensorNoise * random.nextGaussian(), TURNING);
    }

    private static double steps(double value, double step) {
        return Math.rint(value / step) * step;
    }

    private double creeps() {
        return drift * random.nextGaussian();
    }

    /** Its power was gone for a moment. It counts from zero again, and its gyro has calibrated while the robot turned. */
    void restart() {
        x = y = h = 0;
        error = -w;
        calibrating = 0;
        say();
    }

    /** Its gyro counts so many radians per second too much from now on. If it is just calibrating, that is what comes out. */
    void spoilGyro(double tooMuch) {
        if (calibrating > 0) calibratedTurn = -tooMuch * CALIBRATION;
        else error = tooMuch;
    }

    /** It cannot see the floor for a while, for example because the robot drives over something. */
    void hideFloor(double seconds) {
        darkUntil = sim.seconds() + seconds;
    }

    @Override
    public boolean read(Reading into) {
        if (lost.getAsBoolean()) return false;
        // The hub asks a little earlier or later than it says.
        double early = random.nextGaussian() * pods.readJitter * sim.config.sensorNoise;
        into.x = steps(outX + outVx * early, INCHES);
        into.y = steps(outY + outVy * early, INCHES);
        into.heading = steps(Angles.wrap(outH + outW * early), RADIANS);
        into.vx = outVx;
        into.vy = outVy;
        into.turning = outW;
        into.seesFloor = sim.seconds() >= darkUntil;
        into.broken = false;
        return true;
    }

    @Override
    public void beginAt(double x, double y) {
        if (lost.getAsBoolean()) return;
        this.x = x;
        this.y = y;
        h = 0;
        say();
    }

    @Override
    public void calibrate(boolean wait) {
        if (lost.getAsBoolean()) return;
        calibrating = wait ? 0 : CALIBRATION;
        calibratedTurn = 0;
        if (wait) error = creeps();
    }

    @Override
    public boolean isCalibrating() {
        return calibrating > 0;
    }
}
