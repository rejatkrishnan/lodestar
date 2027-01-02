package io.github.rejatkrishnan.lodestar.tuning;

import io.github.rejatkrishnan.lodestar.geometry.Angles;

/**
 * Works out how an OTOS sits on the robot, from what it says while the robot drives ahead, slides to the left and turns around.
 *
 * <p>No robot goes exactly where it wants to. When some of its motors are stronger than others, it goes a little to the left of ahead.
 * The same motors then send it to the back of left. So the truth is somewhere between the two. It is closer to ahead, because the rollers
 * keep a robot in its lane as long as they do not have to turn.
 */
final class OtosFit {
    /** How much of the difference between the two belongs to ahead. That fits best for 160 different robots in the simulator. */
    private static final double SHARE = 0.18;

    private double[] ahead, left, measured; // how far it moved along its own two axes, and how far the robot turned
    private double inches; // what the tape said to the third one
    private double hh, ha, hb; // sums for the line through all turns

    private double angle, scale = 1, forward, side;

    /** The robot went ahead or to the left, and the sensor moved this far along its own two axes. */
    void moved(boolean forward, double a, double b, double turned) {
        if (forward) ahead = new double[] {a, b, turned};
        else left = new double[] {a, b, turned};
    }

    /** The robot turned on the spot. */
    void spun(double a, double b, double turned) {
        hh += turned * turned;
        ha += turned * a;
        hb += turned * b;
    }

    /** Somebody has measured how far the robot really went ahead, in inches. */
    void measured(double a, double b, double turned, double inches) {
        measured = new double[] {a, b, turned};
        this.inches = inches;
    }

    /** What is known about its inches without measuring. */
    void trust(double knownScale) {
        scale = knownScale;
    }

    /** Works out everything from what is known by now. */
    void solve() {
        double first = direction(ahead), second = left == null ? 0 : Angles.wrap(direction(left) - Math.PI / 2 - first);
        angle = Angles.wrap(-first - (leftIsLeft() ? SHARE * second : 0));
        double c = Math.cos(angle), s = Math.sin(angle);
        if (measured != null) {
            double[] way = withoutTurning(measured);
            scale = inches / (way[0] * c - way[1] * s);
        }
        if (hh == 0) return;
        double a = scale * ha / hh, b = scale * hb / hh;
        side = -(a * c - b * s);
        forward = a * s + b * c;
    }

    /** False if the robot slid to the right when it had to slide to the left. One with plain wheels never slides. */
    boolean leftIsLeft() {
        return left == null || Math.abs(Angles.wrap(direction(left) - Math.PI / 2 - direction(ahead))) < Math.toRadians(40);
    }

    /** The robot may also have turned a little. That moves the sensor, because it is not in the middle. */
    private double[] withoutTurning(double[] way) {
        if (hh == 0) return way;
        return new double[] {way[0] - ha / hh * way[2], way[1] - hb / hh * way[2]};
    }

    private double direction(double[] way) {
        double[] moved = withoutTurning(way);
        return Math.atan2(moved[1], moved[0]);
    }

    /** How far the sensor is turned to the left from the robot's front, in radians. */
    double angle() {
        return angle;
    }

    /** How long one of its inches really is. */
    double scale() {
        return scale;
    }

    /** How far it is in front of the point that the robot turns around, in inches. */
    double placeForward() {
        return forward;
    }

    /** How far it is to the left of that point. */
    double placeLeft() {
        return side;
    }

    /** How far it has moved ahead, as the robot sees it, when it has moved this far along its own two axes. */
    double ahead(double a, double b) {
        return scale * (a * Math.cos(angle) - b * Math.sin(angle));
    }

    /** How far it has moved to the left then. */
    double left(double a, double b) {
        return scale * (a * Math.sin(angle) + b * Math.cos(angle));
    }
}
