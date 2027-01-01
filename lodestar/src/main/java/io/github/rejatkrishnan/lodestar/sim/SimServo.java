package io.github.rejatkrishnan.lodestar.sim;

import io.github.rejatkrishnan.lodestar.hardware.CrServoIO;
import io.github.rejatkrishnan.lodestar.hardware.ServoIO;

/** A simulated servo of either kind. */
public final class SimServo implements ServoIO, CrServoIO, SimHub.Device {
    /** One that goes to positions turns through so much of its range in a second. */
    public double speed = 0.9;

    /** Such a one that nothing ever tells anything stays limp here, from 0 to 1. */
    public double place = 0.5;

    private double signal = Double.NaN;
    private SimMotor motor; // in a continuous one, or null

    /** Time goes on. */
    void step(double seconds) {
        if (motor != null || Double.isNaN(signal)) return;
        double most = speed * seconds;
        place += Math.max(-most, Math.min(most, Math.max(0, Math.min(1, signal)) - place));
    }

    /** This is a continuous servo, with such a motor in it. */
    void turns(SimMotor its) {
        motor = its;
    }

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
        give(Double.isNaN(power) ? 0 : power);
    }

    @Override
    public void give(double value) {
        signal = value;
        if (motor != null) motor.setPower(value);
    }

    @Override
    public void letGo() {
        signal = Double.NaN;
        if (motor != null) motor.letGo();
    }
}
