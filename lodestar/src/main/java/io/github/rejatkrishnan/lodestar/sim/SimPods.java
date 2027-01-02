package io.github.rejatkrishnan.lodestar.sim;

import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import java.util.Random;

/** Simulated odometry wheels, encoders of the drive motors and gyro: tick rounding, a small scale error, slip noise and drift. */
public final class SimPods {
    private final MecanumSim sim;
    private final Random random;

    /** Where the wheels are, inches from the robot's center. */
    public double forwardLeft = 3.2, forwardRightLeft = -5.6, strafeForward = -4.1;

    public boolean forwardReversed, forwardRightReversed, strafeReversed;
    public double ticksPerInch = 505.3;

    /** What the encoder of a drive motor counts while its wheel turns once. This is a goBILDA motor with 312 RPM. */
    public double ticksPerTurn = 537.7;

    /** Scale error of the wheels, such as 0.002 for 0.2 percent. */
    public double scaleError = 0.002;

    /** Random wheel error, inches per square root of an inch rolled. */
    public double slip = 0.004;

    /** How much of its way a wheel really rolls: all of it if this is 1, and nothing if it is stuck. */
    public double forwardRolls = 1, strafeRolls = 1;

    /** Which wheel each port counts: the forward one (0), the right one of two forward ones (1), or the one that rolls sideways (2). */
    public final int[] cables = {0, 1, 2};

    /** Gyro drift in radians per second, and scale error. */
    public double gyroDrift = 0.00006, gyroScale = 0.0008;

    /**
     * How exactly the moment of a reading is known, in seconds. On a real robot readings arrive a little early
     * or late, and the frame shakes, so speeds worked out from them are noisy. This much matches a real robot.
     */
    public double readJitter = 0.0006;

    private double forward, forwardRight, strafe, gyro;
    private double forwardRate, forwardRightRate, strafeRate, gyroRate;
    private double readAt = Double.NaN, early;
    private double shaking, humming, tremble, trembled; // seconds left, how far that has turned the robot, and all of it so far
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

    /** Somebody has lifted the robot and turned it. Its wheels have not rolled. */
    void carried() {
        gyro += Angles.wrap(sim.truePose().heading - last.heading) * (1 + gyroScale);
        replaced();
    }

    /** Counts from zero again. */
    void restart() {
        forward = forwardRight = strafe = 0;
    }

    /** Makes the robot tremble for a while without going anywhere, as hands on it do. */
    void shake(double seconds) {
        shaking = seconds;
    }

    /** Makes the robot tremble quickly and very little for a while, as a flywheel does. This much matches a real robot. */
    void hum(double seconds) {
        humming = seconds;
    }

    /** Somebody turns an odometry wheel by hand: the forward one (0), the right one of two forward ones (1), or the one that rolls sideways (2). */
    public void turnByHand(int wheel, double inches) {
        if (wheel == 0) forward += forwardRolls * inches;
        else if (wheel == 1) forwardRight += inches;
        else strafe += strafeRolls * inches;
    }

    /** Rolls the wheels to match how the robot moved. Call often, at least every 2 ms. */
    public void roll(double dt) {
        Pose now = sim.truePose();
        double turn = now.heading - last.heading;
        double middle = last.heading + turn / 2;
        double c = Math.cos(middle), s = Math.sin(middle);
        double gx = now.x - last.x, gy = now.y - last.y;
        double dx = gx * c + gy * s, dy = -gx * s + gy * c;
        double f = forwardRolls * noisy(dx - forwardLeft * turn), r = noisy(dx - forwardRightLeft * turn);
        double st = strafeRolls * noisy(dy + strafeForward * turn), g = turn * (1 + gyroScale) + gyroDrift * dt;
        if (shaking > 0 || humming > 0) {
            boolean hands = shaking > 0;
            double k = dt / (hands ? 0.05 : 0.004), size = hands ? 0.0005 : 0.00008;
            double more = -k * tremble + size * Math.sqrt(2 * k) * random.nextGaussian();
            shaking -= dt;
            humming -= dt;
            tremble += more;
            trembled += more;
            g += more;
        }
        forward += f;
        forwardRight += r;
        strafe += st;
        gyro += g;
        double k = Math.min(1, dt / 0.004);
        forwardRate += k * (f / dt - forwardRate);
        forwardRightRate += k * (r / dt - forwardRightRate);
        strafeRate += k * (st / dt - strafeRate);
        gyroRate += k * (g / dt - gyroRate);
        last = now;
    }

    /** All wheels and the gyro are read at the same moment, which is not exactly the moment the code thinks. */
    private double early() {
        if (sim.seconds() != readAt) {
            readAt = sim.seconds();
            early = random.nextGaussian() * readJitter * sim.config.sensorNoise;
        }
        return early;
    }

    private double noisy(double inches) {
        double skid = slip * sim.config.sensorNoise * Math.sqrt(Math.abs(inches));
        return inches * (1 + scaleError) + random.nextGaussian() * skid;
    }

    private double ticks(double inches, boolean reversed) {
        return Math.rint(inches * ticksPerInch) / ticksPerInch * (reversed ? -1 : 1);
    }

    /** How far hands, or a flywheel, have turned the robot so far. The world does not know that. */
    double trembled() {
        return trembled;
    }

    double exactForward() {
        return counts(0, 0);
    }

    double exactStrafe() {
        return counts(2, 0);
    }

    double exactGyro() {
        return gyro;
    }

    public double forward() {
        return counts(0, early());
    }

    public double forwardRight() {
        return counts(1, early());
    }

    public double strafe() {
        return counts(2, early());
    }

    /** How fast the wheel at a port rolls, in inches per second as its encoder counts. */
    double speed(int port) {
        int wheel = cables[port];
        if (wheel == 0) return forwardReversed ? -forwardRate : forwardRate;
        if (wheel == 1) return forwardRightReversed ? -forwardRightRate : forwardRightRate;
        return strafeReversed ? -strafeRate : strafeRate;
    }

    /** What a port has counted, so many seconds later than at this moment. */
    private double counts(int port, double later) {
        int wheel = cables[port];
        if (wheel == 0) return ticks(forward + forwardRate * later, forwardReversed);
        if (wheel == 1) return ticks(forwardRight + forwardRightRate * later, forwardRightReversed);
        return ticks(strafe + strafeRate * later, strafeReversed);
    }

    public double gyro() {
        return gyro + gyroRate * early();
    }

    /** What the encoder of a drive motor has counted, if it counts up when its wheel rolls forward. */
    double driveWheel(int wheel) {
        return Math.rint((sim.turns(wheel) + sim.turnsPerSecond(wheel) * early()) * ticksPerTurn);
    }
}
