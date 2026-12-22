package io.github.rejatkrishnan.lodestar.geometry;

/** Angle helpers. Everything here is in radians. */
public final class Angles {
    private Angles() {}

    /** The same angle, written between -pi and pi. */
    public static double wrap(double radians) {
        double a = radians % (2 * Math.PI);
        if (a > Math.PI) a -= 2 * Math.PI;
        if (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }

    /** {@code angle} shifted by whole turns until it is as close as possible to {@code reference}. */
    public static double unwrap(double angle, double reference) {
        return reference + wrap(angle - reference);
    }
}
