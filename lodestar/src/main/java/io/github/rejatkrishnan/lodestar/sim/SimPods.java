package io.github.rejatkrishnan.lodestar.sim;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import java.util.Random;

/** Simulated odometry wheels and gyro: tick rounding, a small scale error, slip noise and drift. */
public final class SimPods {
    private final MecanumSim sim;
    private final Random random;

    /** Where the wheels are, inches from the robot's center. */
    public double forwardLeft = 3.2, forwardRightLeft = -5.6, strafeForward = -4.1;

    public boolean forwardReversed, forwardRightReversed, strafeReversed;
    public double ticksPerInch = 505.3;

    /** Scale error of the wheels, such as 0.002 for 0.2 percent. */
    public double scaleError = 0.002;

    /** Random wheel error, inches per square root of an inch rolled. */
    public double slip = 0.004;

    /** Gyro drift in radians per second, and scale error. */
    public double gyroDrift = 0.00006, gyroScale = 0.0008;

    private double forward, forwardRight, strafe, gyro;
    private Pose last;

    public SimPods(MecanumSim sim, long seed) {
        this.sim = sim;
        this.random = new Random(seed);
        this.last = sim.truePose();
    }

    /** Call after moving the robot by hand with {@link MecanumSim#place}. */
    public void replaced() {
        last = sim.truePose();
    }

    /** Rolls the wheels to match how the robot moved. Call often, at least every 2 ms. */
    public void roll(double dt) {
        Pose now = sim.truePose();
        double turn = now.heading - last.heading;
        double middle = last.heading + turn / 2;
        double c = Math.cos(middle), s = Math.sin(middle);
        double gx = now.x - last.x, gy = now.y - last.y;
        double dx = gx * c + gy * s, dy = -gx * s + gy * c;
        forward += noisy(dx - forwardLeft * turn);
        forwardRight += noisy(dx - forwardRightLeft * turn);
        strafe += noisy(dy + strafeForward * turn);
        gyro += turn * (1 + gyroScale) + gyroDrift * dt;
        last = now;
    }

    private double noisy(double inches) {
        return inches * (1 + scaleError) + random.nextGaussian() * slip * Math.sqrt(Math.abs(inches));
    }

    private double ticks(double inches, boolean reversed) {
        return Math.rint(inches * ticksPerInch) / ticksPerInch * (reversed ? -1 : 1);
    }

    public double forward() {
        return ticks(forward, forwardReversed);
    }

    public double forwardRight() {
        return ticks(forwardRight, forwardRightReversed);
    }

    public double strafe() {
        return ticks(strafe, strafeReversed);
    }

    public double gyro() {
        return gyro;
    }
}
