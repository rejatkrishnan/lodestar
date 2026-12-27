package io.github.rejatkrishnan.lodestar.tuning;

import io.github.rejatkrishnan.lodestar.control.Drivetrain;

/**
 * Notices a drive motor that stops working while the robot tunes itself, such as one whose cable comes off. All the numbers would be
 * wrong then.
 *
 * <p>Whenever the wheels push hard, this asks one motor after the other for its current. One that draws nothing twice does nothing. A hub
 * with a broken sensor would say that all the time, so each motor first has to show that the hub can measure it.
 */
final class MotorCheck {
    /** What a drive motor draws for each volt that pushes it. This suits all motors that are strong enough to drive a robot. */
    private static final double AMPS = 0.7;

    /** A motor that should draw at least so many amps says for sure whether it works. Less than {@code NOTHING} may be a mistake. */
    private static final double CLEAR = 1, NOTHING = 0.2;

    /** Seconds until it asks the same motor again: when it works, and when it drew nothing, so that this was not just a bad reading. */
    private static final double LATER = 0.5, SOON = 0.05;

    /** The motors that turned their wheels, although the hub said that they draw nothing. */
    final boolean[] unknown = new boolean[4];

    private final Drivetrain wheels;
    private final double[] asksAt = new double[4];
    private final boolean[] silent = new boolean[4];
    private int next;

    MotorCheck(Drivetrain wheels) {
        this.wheels = wheels;
    }

    /** The same motors, in another order. */
    MotorCheck(Drivetrain wheels, MotorCheck before, int[] order) {
        this(wheels);
        for (int i = 0; i < 4; i++) unknown[i] = before.unknown[order[i]];
    }

    /** What the motor draws, in amps, or NaN if the hub can't measure it. */
    double amps(int motor) {
        return unknown[motor] ? Double.NaN : wheels.amps(motor);
    }

    /**
     * The motor was told to turn its wheel, one way or the other. If it did that and drew nothing, then the hub can't measure its current.
     *
     * @param most the most that it drew meanwhile, or NaN if nobody has asked
     * @param turned whether its wheel turned
     * @return false if it did nothing at all
     */
    boolean works(int motor, double most, boolean turned) {
        if (!(most < NOTHING)) return true;
        unknown[motor] |= turned;
        return turned;
    }

    /**
     * Asks one of the motors, unless it has just asked them all.
     *
     * @param powers what the motors have had for a moment now
     * @param back about how many volts each of them makes itself, because its wheel turns
     * @return the motor that does nothing, or -1
     */
    int ask(double now, double[] powers, double volts, double back) {
        for (int k = 0; k < 4; k++) {
            int motor = (next + k) % 4;
            double power = Math.abs(powers[motor]);
            if (unknown[motor] || now < asksAt[motor] || AMPS * power * (power * volts - back) < CLEAR) continue;
            next = motor + 1;
            boolean nothing = wheels.amps(motor) < NOTHING, again = silent[motor];
            silent[motor] = nothing;
            asksAt[motor] = now + (nothing ? SOON : LATER);
            return nothing && again ? motor : -1;
        }
        return -1;
    }
}
