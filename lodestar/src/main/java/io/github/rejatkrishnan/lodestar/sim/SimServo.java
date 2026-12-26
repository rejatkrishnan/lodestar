package io.github.rejatkrishnan.lodestar.sim;

import io.github.rejatkrishnan.lodestar.hardware.CrServoIO;
import io.github.rejatkrishnan.lodestar.hardware.ServoIO;

/** A simulated servo of either kind. It is at once where it should be. */
public final class SimServo implements ServoIO, CrServoIO, SimHub.Device {
    private double signal = Double.NaN;

    /** Its position, or the power of a continuous servo. NaN as long as its hub tells it nothing. Then it is limp. */
    public double signal() {
        return signal;
    }

    @Override
    public void setPosition(double position) {
        if (!Double.isNaN(position)) signal = position;
    }

    @Override
    public void setPower(double power) {
        signal = Double.isNaN(power) ? 0 : power;
    }

    @Override
    public void give(double value) {
        signal = value;
    }

    @Override
    public void letGo() {
        signal = Double.NaN;
    }
}
