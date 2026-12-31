package io.github.rejatkrishnan.lodestar.sim;

import io.github.rejatkrishnan.lodestar.control.DriveModel;
import io.github.rejatkrishnan.lodestar.localization.DriveWheels;

/** The physical robot being simulated. SI units unless noted. Change any field before use. */
public class SimConfig {
    private static final double INCH = 0.0254, GRAVITY = 9.81;

    /** Kilograms that a robot weighs at least and at most, and how hard it can be to turn compared with that, in square meters. */
    private static final double LIGHTEST = 3, HEAVIEST = 30, LEAST_WIDE = 0.01, MOST_WIDE = 0.06;

    public double mass = 13.6;
    public double inertia = 0.50;

    /** Center of mass, meters forward and left of the robot's center. */
    public double comForward = 0.01, comLeft = -0.008;

    /** How high the center of mass is. A high one makes the wheels lift when the robot is pushed hard. */
    public double comHeight = 0.13;

    /**
     * How unevenly the four wheels stand on the floor, because the frame is a little twisted. With 0.3 the front left and
     * back right wheels carry 30% less than their share, and the other two 30% more. With -0.3 it is the other way round.
     */
    public double twistedFrame = 0;

    /**
     * How a robot rocks on its wheels when it is pushed: how often per second, how quickly that dies out (1 is at
     * once), and how much of a sudden push goes into rocking, compared with moving the whole robot. A tall robot
     * rocks more. The odometry wheels feel it, because they touch the floor.
     */
    public double rockFrequency = 11, rockDamping = 0.15, rockShare = 0;

    public double halfWheelbase = 0.165, halfTrack = 0.175;
    public double wheelRadius = 0.052;

    /** Motor and gearbox, at the output shaft. Defaults: goBILDA 5203, 312 RPM. */
    public double stallTorque = 2.38, stallCurrent = 9.2, freeSpeed = 32.67, freeCurrent = 0.25;

    /** How hard it is to spin up a wheel and its motor. Most of it is the inside of the motor, which turns 19 times as fast here. */
    public double wheelInertia = 0.003;

    /** Friction in the gears and bearings, and of the wheel on the soft tiles. */
    public double gearFriction = 0.14;

    /** What rubs at a single wheel on top of that, in newton-meters: front left, front right, back left, back right. 5 hold it tight. */
    public final double[] rubs = new double[4];

    /**
     * Share of the motor's torque that is lost in the gears and rollers. It weakens the motor when it drives the
     * robot and helps it when it brakes.
     */
    public double gearLoss = 0.15;

    /** Grip of the rollers on the foam tiles. */
    public double grip = 0.85;

    /** How much of the robot's weight rests on its wheels. That is less than 1 while it hangs on something that it has driven onto. */
    public double onWheels = 1;

    /**
     * How far the robot slides to the side while its wheels turn as far as for driving an inch ahead, in inches. The rollers of real
     * wheels give way, so there it is less than 1.
     */
    public double slides = 1;

    /**
     * What it takes to turn the rollers, as a fraction of the load. They only turn when the wheel moves to the side or slips. So this
     * holds a robot back that drifts to the side while it drives ahead, and not one that drives straight.
     */
    public double rollerDrag = 0.055;

    /**
     * What it takes to twist the rollers on the tiles when the robot turns, in newton meters for all four together.
     * They give a little first, by about {@link #twistGive} degrees, and spring back when the push ends.
     */
    public double twistDrag = 0, twistGive = 0.4;

    /** Small differences between the four motors. */
    public double[] motorStrength = {1.0, 0.97, 1.02, 0.99};

    public double batteryVolts = 13.0;
    public double batteryResistance = 0.055;

    /** Seconds from "set power" to the motor seeing it. */
    public double commandDelay = 0.008;

    /**
     * True for the motor drivers in a REV hub: a turning motor that gets less power than it makes by itself
     * coasts. False for drivers that brake it down to the speed that fits the power.
     */
    public boolean coastsAtLowPower = true;

    /** When true a motor given exactly zero power spins freely instead of braking. */
    public boolean floatAtZero = false;

    /** How noisy the sensors are. 1 is like a real robot, 0 is perfect. */
    public double sensorNoise = 1;

    /** A steady push on the robot in the field frame, newtons, such as a tilted floor. */
    public double pushX = 0, pushY = 0;

    /**
     * Makes a robot that drives like the one that Auto Tune has measured: as fast, as strong and as heavy.
     *
     * <p>Auto Tune doesn't measure all of that by itself. For example, gears lose some of the motors' push, so a robot seems to be heavier to
     * it than it is. The first number in most of these lines makes up for that. Each is the middle of what 240 simulated robots have
     * shown, and most of them were less than 10% away from it.
     *
     * @param wheels how the encoders of its drive motors count, or null if nobody has measured that
     * @param hardest how hard it can be pushed before its wheels lift, in in/s^2, or infinite if it never lifts them
     */
    static SimConfig like(DriveModel m, DriveWheels wheels, double hardest) {
        SimConfig c = new SimConfig();
        double resistance = 12 / c.stallCurrent, r = c.wheelRadius;
        // It has the same motors with other gears. What turns more slowly pushes harder by just as much.
        double slower = 1.01 * m.kVx * r / INCH * c.freeSpeed / (12 - c.freeCurrent * resistance);
        c.freeSpeed /= slower;
        c.stallTorque *= slower;
        c.wheelInertia = 0.0005 + 0.0026 * slower * slower;
        double push = 4 * c.stallTorque / 12 / r, spin = 4 * c.wheelInertia / (r * r); // newtons per volt, and kilograms to spin up, too
        c.mass = within(LIGHTEST, 0.845 * (m.kAx + m.kAy) / 2 / INCH * push - spin, HEAVIEST);
        double arm = (wheels != null ? 0.983 * wheels.turning * wheels.ahead : 0.99 * m.kVw / m.kVx) * INCH;
        c.halfWheelbase = c.halfTrack = arm / 2;
        c.inertia = c.mass * within(LEAST_WIDE, (0.915 * m.kAw * push * arm - spin * arm * arm) / c.mass, MOST_WIDE);

        double rollers = Math.max(0, m.kSy - m.kSx), scrubs = Math.max(0, m.kSw - m.kSx - rollers / 2), weight = c.mass * GRAVITY;
        c.gearFriction = 0.77 * m.kSx * push * r / 4;
        c.rollerDrag = 0.43 * rollers * push * Math.sqrt(2) / weight;
        c.twistDrag = scrubs * push * arm;
        c.grip = 0.92 * (m.maxBrakeX + m.maxBrakeY) / 2 * INCH * Math.sqrt(2) / GRAVITY;
        c.slides = wheels != null ? 1.02 * wheels.sideways / wheels.ahead : m.kVx / m.kVy;
        c.comForward = 2.2 * m.weightAhead * c.halfWheelbase;
        c.comLeft = 2.9 * m.weightLeft * c.halfTrack;
        c.twistedFrame = 1.2 * m.twist;
        if (hardest < Double.POSITIVE_INFINITY) c.comHeight = GRAVITY / (hardest * INCH) * (c.halfWheelbase - Math.abs(c.comForward));
        c.commandDelay = 0.75 * m.latency;
        if (m.batterySag > 0) c.batteryResistance = 8.4 * m.batterySag * c.stallCurrent / 12 / 4;
        return c;
    }

    private static double within(double low, double value, double high) {
        return Math.max(low, Math.min(high, value));
    }
}
