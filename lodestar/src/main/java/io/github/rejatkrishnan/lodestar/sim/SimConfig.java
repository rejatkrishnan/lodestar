package io.github.rejatkrishnan.lodestar.sim;

/** The physical robot being simulated. SI units unless noted. Change any field before use. */
public class SimConfig {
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
}
