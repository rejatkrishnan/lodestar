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
     * What its hub itself has counted. That is less than {@link #ticks} if the hub was without power since the program began, because it
     * starts at zero then.
     */
    default double hubTicks() {
        return ticks();
    }

    /**
     * When {@link #ticks} was read, on the robot's clock. A hub answers a few milliseconds after the loop began, sometimes
     * more, and a fast wheel turns several ticks in that time.
     */
    double readAt();

    /** False when the hub took much longer than usual to answer, so that {@link #readAt} may be some milliseconds off. */
    default boolean readOnTime() {
        return true;
    }

    /** False while its hub does not answer. Then {@link #ticks} stays as it was, and a new power gets there later. */
    default boolean answers() {
        return true;
    }

    /** How often its hub was without power since the program began. Nobody knows how far it has moved while that was so. */
    default int restarts() {
        return 0;
    }

    /** About when its hub lost its power the last time, on the robot's clock. Negative infinity if it never did. */
    default double lostAt() {
        return Double.NEGATIVE_INFINITY;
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
