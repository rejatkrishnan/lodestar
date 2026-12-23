package io.github.rejatkrishnan.lodestar;

import java.util.function.DoubleSupplier;

/**
 * Knows which way the robot faces when its odometry has failed, so that "forward" on the stick stays the same for the
 * driver. That is what the Control Hub's own gyro is for.
 *
 * <p>Asking it takes about 2 ms. So it is only asked once a second how it fits the heading, and on every loop when it is
 * needed.
 */
final class SpareGyro {
    private static final double INTERVAL = 1;

    private final DoubleSupplier gyro;
    private double ahead = Double.NaN, askedAt = Double.NaN;

    /** @param gyro a heading in radians, NaN when it cannot be read, or null if there is no gyro */
    SpareGyro(DoubleSupplier gyro) {
        this.gyro = gyro;
    }

    /** Learns how the two fit together, as long as the heading is known. */
    void follow(double now, double heading) {
        if (now - askedAt < INTERVAL) return;
        askedAt = now;
        set(heading);
    }

    /** From here on, the robot faces this way. */
    void set(double heading) {
        double says = gyro == null ? Double.NaN : gyro.getAsDouble();
        if (!Double.isNaN(says)) ahead = heading - says;
    }

    /** The heading in radians, or NaN if this does not know it either. */
    double heading() {
        return gyro == null ? Double.NaN : ahead + gyro.getAsDouble();
    }
}
