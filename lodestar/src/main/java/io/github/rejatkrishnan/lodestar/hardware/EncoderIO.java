package io.github.rejatkrishnan.lodestar.hardware;

/** An encoder. Mostly it sits on a motor, see {@link MotorIO}. But it may also sit on the shaft that a motor or a servo turns. */
public interface EncoderIO {
    /** Its position in ticks. It counts on past a whole turn. */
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

    /** False while its hub does not answer. Then {@link #ticks} stays as it was. */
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

    /**
     * How often it has jumped to where nothing can have brought it in so short a time. Then its cable has come off, or it makes contact again. Only
     * one that always knows its angle can do that, see {@link #turn}.
     */
    default int jumps() {
        return 0;
    }

    /** Its speed in ticks per second. */
    double ticksPerSecond();

    /**
     * How many ticks a whole turn has, if it always knows its angle, no matter what it was turned while nobody has read it. Or 0 for an encoder
     * that only counts from where it was at first.
     */
    default double turn() {
        return 0;
    }
}
