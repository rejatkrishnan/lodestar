package io.github.rejatkrishnan.lodestar.geometry;

import java.util.Locale;

/** A velocity: inches per second along x and y, and radians per second counter-clockwise. */
public final class Twist {
    public static final Twist ZERO = new Twist(0, 0, 0);

    public final double vx;
    public final double vy;
    public final double omega;

    public Twist(double vx, double vy, double omega) {
        this.vx = vx;
        this.vy = vy;
        this.omega = omega;
    }

    /** Linear speed in inches per second. */
    public double speed() {
        return Math.hypot(vx, vy);
    }

    /** False if one of its numbers is none, such as after a division by zero. */
    public boolean isFinite() {
        return !(Double.isNaN(vx + vy + omega) || Double.isInfinite(vx + vy + omega));
    }

    /** Turns a robot-frame velocity (forward, left) into a field-frame one, or back with -heading. */
    public Twist rotate(double radians) {
        double c = Math.cos(radians), s = Math.sin(radians);
        return new Twist(vx * c - vy * s, vx * s + vy * c, omega);
    }

    @Override
    public String toString() {
        return String.format(
                Locale.US, "(%.1f, %.1f in/s, %.0f deg/s)", vx, vy, Math.toDegrees(omega));
    }
}
