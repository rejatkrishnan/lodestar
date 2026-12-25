package io.github.rejatkrishnan.lodestar.localization;

import java.util.function.DoubleSupplier;

/**
 * Knows by the Control Hub's own gyro which way the robot faces when its odometry has failed. So "forward" on the stick stays the same for
 * the driver, and the drive wheels go on with the right heading.
 *
 * <p>Asking it takes about 2 ms. So it is only asked once a second how it fits the heading, and on every loop when it is
 * needed.
 */
public final class SpareGyro {
    /**
     * It is asked so often, in seconds, but only while the robot turns slower than this, in radians per second. Otherwise the two would not
     * say the same because they are not read at the same moment. If the robot turns quickly for as long as the last number, it is asked then.
     */
    private static final double INTERVAL = 1, SLOWLY = 0.3, AT_LEAST = 5;

    private final DoubleSupplier gyro;
    private double ahead = Double.NaN, odometryAhead = Double.NaN, askedAt = Double.NaN;

    /** @param gyro a heading in radians, NaN when it cannot be read, or null if there is no gyro */
    public SpareGyro(DoubleSupplier gyro) {
        this.gyro = gyro;
    }

    /** The gyro itself: a heading in radians, NaN when it cannot be read. Null if there is none. */
    public DoubleSupplier gyro() {
        return gyro;
    }

    /**
     * Learns how they fit together, as long as the odometry works.
     *
     * @param heading which way the robot faces on the field, in radians
     * @param its the same as its odometry says it
     * @param turning how fast the robot turns, in radians per second
     */
    public void follow(double now, double heading, double its, double turning) {
        if (now - askedAt < (Math.abs(turning) < SLOWLY ? INTERVAL : AT_LEAST)) return;
        askedAt = now;
        double says = ask();
        if (Double.isNaN(says)) return;
        ahead = heading - says;
        odometryAhead = its - says;
    }

    /** From here on, the robot faces this way on the field. */
    public void set(double heading) {
        double says = ask();
        if (!Double.isNaN(says)) ahead = heading - says;
    }

    /** Which way the robot faces on the field, in radians, or NaN if this does not know it either. */
    public double heading() {
        return ahead + ask();
    }

    /** What the odometry would say about the heading when the gyro says this, or NaN if nobody knows. */
    double odometrysHeading(double says) {
        return odometryAhead + says;
    }

    private double ask() {
        return gyro == null ? Double.NaN : gyro.getAsDouble();
    }
}
