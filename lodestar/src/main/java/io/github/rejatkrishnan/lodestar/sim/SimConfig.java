package io.github.rejatkrishnan.lodestar.sim;

/** The physical robot being simulated. SI units unless noted. Change any field before use. */
public class SimConfig {
    public double mass = 13.6;
    public double inertia = 0.50;

    /** Center of mass, meters forward and left of the robot's center. */
    public double comForward = 0.01, comLeft = -0.008;

    public double comHeight = 0.13;
    public double halfWheelbase = 0.165, halfTrack = 0.175;
    public double wheelRadius = 0.052;

    /** Motor and gearbox, at the output shaft. Defaults: goBILDA 5203, 312 RPM. */
    public double stallTorque = 2.38, stallCurrent = 9.2, freeSpeed = 32.67, freeCurrent = 0.25;

    public double wheelInertia = 0.0055;
    public double gearFriction = 0.07;

    /** Grip of the rollers on the foam tiles. */
    public double grip = 0.85;

    /** Drag of the rollers when they roll sideways, as a fraction of the load. */
    public double rollerDrag = 0.07;

    /** Small differences between the four motors. */
    public double[] motorStrength = {1.0, 0.97, 1.02, 0.99};

    public double batteryVolts = 13.0;
    public double batteryResistance = 0.055;

    /** Seconds from "set power" to the motor seeing it. */
    public double commandDelay = 0.008;

    /** When true a motor given exactly zero power spins freely instead of braking. */
    public boolean floatAtZero = false;

    /** A steady push on the robot in the field frame, newtons, such as a tilted floor. */
    public double pushX = 0, pushY = 0;
}
