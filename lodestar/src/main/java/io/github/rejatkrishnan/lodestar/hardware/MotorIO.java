package io.github.rejatkrishnan.lodestar.hardware;

/** A motor. Repeated or tiny changes in power are not sent, which keeps the loop fast. */
public interface MotorIO {
    /** Power from -1 to 1. */
    void setPower(double power);

    void setReversed(boolean reversed);

    /** Brake or coast when the power is zero. */
    void setBrake(boolean brake);

    /** Encoder position in ticks. */
    double ticks();

    /** Encoder speed in ticks per second. */
    double ticksPerSecond();
}
