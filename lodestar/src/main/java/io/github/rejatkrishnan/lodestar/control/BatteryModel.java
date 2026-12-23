package io.github.rejatkrishnan.lodestar.control;

/**
 * The battery's voltage at this very moment. It drops by volts as soon as the motors push, but reading it takes
 * time, so it is read only now and then. This works out what it is in between.
 *
 * <p>The load is given in volts: the sum over all motors of the power times the volts that push the motor.
 */
public final class BatteryModel {
    /** How far the voltage drops for each volt of load. About a tenth for an FTC battery and its wires. */
    private static final double SAG = 0.09;

    private double open = Double.NaN;
    private double lastReading = Double.NaN;

    /** Takes in the newest reading, which may be the same as last time, and the load when it was taken. */
    public void read(double volts, double load) {
        if (volts == lastReading) return;
        lastReading = volts;
        double now = volts + SAG * load;
        open = Double.isNaN(open) ? now : open + 0.4 * (now - open);
    }

    /** The voltage under a load. */
    public double under(double load) {
        return Math.max(7, Math.min(14.5, open - SAG * load));
    }

    /** The voltage with nothing running. */
    public double open() {
        return open;
    }
}
