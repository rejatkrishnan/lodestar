package io.github.rejatkrishnan.lodestar.sim;

import io.github.rejatkrishnan.lodestar.hardware.EncoderIO;
import java.util.Random;

/** A simulated encoder that does not belong to a motor. It sits on the shaft that a simulated motor or servo turns. */
public final class SimEncoder implements EncoderIO {
    /** Volts of an analog one for a whole turn, and ticks for that. */
    static final double VOLTS = 3.3, TURN = 1024;

    /** An analog one only says something new after so many turns. So it doesn't jump back and forth where its voltage begins anew. */
    private static final double STICKS = 0.0005;

    /** Say so before INIT: it is plugged into an analog port, and its voltage always says how it is turned. */
    public boolean isAnalog;

    /** True when it counts down while its mechanism goes up. */
    public boolean countsBackward;

    /** True while its cable is off. One that counts stays at its last number then. An analog port says {@link #open}. */
    public boolean unplugged;

    /** Volts of an analog port without a cable. Nobody has measured that. */
    public double open;

    /** For an analog one: what it would say in ticks where its mechanism begins, and by how many volts each reading is wrong. */
    public double begins = 200, noise = 0.002;

    private final MecanumSim sim;
    private final Random random = new Random(5);
    private SimMotor motor; // that turns its shaft, or null if nothing does
    private double counted, countedAt, readAt;
    private double says = Double.POSITIVE_INFINITY, average; // for an analog one: in turns, and in volts
    private boolean stepped;

    SimEncoder(MecanumSim sim) {
        this.sim = sim;
        readAt = sim.seconds();
    }

    /** From now on it sits on the shaft that this motor or servo turns. */
    public void sitsOn(SimMotor turns) {
        motor = turns;
        countedAt = Math.rint(motor.shaft());
    }

    @Override
    public double ticks() {
        readAt = sim.seconds();
        if (motor == null) return 0;
        double now = Math.rint(motor.shaft());
        if (!unplugged) counted += countsBackward ? countedAt - now : now - countedAt;
        countedAt = now;
        return counted;
    }

    @Override
    public double readAt() {
        return readAt;
    }

    /** The hub counts the ticks of the last 50 ms. */
    @Override
    public double ticksPerSecond() {
        if (motor == null || unplugged) return 0;
        double lately = Math.rint(motor.shaft()) - Math.rint(motor.shaftBefore());
        return 20 * (countsBackward ? -lately : lately);
    }

    /** The world has moved on a little. A hub reads the average of the last moments, also when the voltage begins anew in between. */
    void step() {
        if (!isAnalog) return;
        double turns = (begins + (motor == null ? 0 : countsBackward ? -motor.shaft() : motor.shaft())) / TURN;
        if (Math.abs(turns - says) > STICKS) says = turns;
        average += (VOLTS * (says - Math.floor(says)) - average) * (stepped ? 0.6 : 1);
        stepped = true;
    }

    /** What an analog port reads now. */
    double volts() {
        if (!stepped) step();
        double now = (unplugged ? open : average) + noise * random.nextGaussian();
        return Math.max(0, Math.min(VOLTS, Math.rint(1000 * now) / 1000));
    }
}
