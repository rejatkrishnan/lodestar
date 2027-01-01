package io.github.rejatkrishnan.lodestar.hardware;

/** A motor and its encoder. Repeated or tiny changes in power are not sent, which keeps the loop fast. */
public interface MotorIO extends EncoderIO {
    /** Power from -1 to 1. While its hub does not answer, a new power gets there later. */
    void setPower(double power);

    /** Turns around the motor and its encoder. */
    void setReversed(boolean reversed);

    /** Brake or coast when the power is zero. */
    void setBrake(boolean brake);

    /** What the motor draws right now, or NaN if nobody can tell. The answer takes as long as a third of a loop, so rarely ask. */
    default double amps() {
        return Double.NaN;
    }

    /** About how fast the encoder turns at full power. Gears do not matter, because the encoder sits on the motor itself. */
    default double topTicksPerSecond() {
        return 2400;
    }
}
