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

    /**
     * When {@link #ticks} was read, on the robot's clock. A hub answers a few milliseconds after the loop began, sometimes
     * more, and a fast wheel turns several ticks in that time.
     */
    double readAt();

    /** False when the hub took much longer than usual to answer, so that {@link #readAt} may be some milliseconds off. */
    default boolean readOnTime() {
        return true;
    }

    /** Encoder speed in ticks per second. */
    double ticksPerSecond();

    /** What the motor draws right now, or NaN if nobody can tell. The answer takes as long as a third of a loop, so rarely ask. */
    default double amps() {
        return Double.NaN;
    }

    /** About how fast the encoder turns at full power. Gears do not matter, because the encoder sits on the motor itself. */
    default double topTicksPerSecond() {
        return 2400;
    }
}
