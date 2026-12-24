package io.github.rejatkrishnan.lodestar.control;

/**
 * Turns the volts a controller wants at a motor into the power to send to a REV hub.
 *
 * <p>A hub lets go of the motor between its pulses. Power in the direction the motor already turns, but less than
 * the turning motor makes by itself, therefore does not slow it down: it coasts. No power at all brakes it, and
 * power the other way brakes it harder. Anything in between has to be done by taking turns, coasting in one loop
 * and braking in the next, so that it is right on average.
 *
 * <p>It begins with a brake. Coasting for the first few loops would be just as right on average, but by then a robot that
 * wants to stop has gone too far.
 *
 * <p>Make one of these for each motor.
 */
public final class MotorDriver {
    /** Enough for the hub to count as power, and not nearly enough to turn anything. */
    private static final double COAST = 0.02;

    /** As long as the motor pushes, so much of a brake counts as owed already. It gets so much closer to that in each loop. */
    private static final double READY = 0.4, SOON = 0.4;

    private final boolean floats;
    private double owed; // braking still to be done, in loops

    /** For a motor that is set to brake when it gets no power. */
    public MotorDriver() {
        this(false);
    }

    /** @param floats true for a motor that is set to coast when it gets no power. A touch of power the other way brakes it. */
    public MotorDriver(boolean floats) {
        this.floats = floats;
    }

    /**
     * @param wanted the volts the controller wants
     * @param back the volts the motor makes by itself at its present speed
     * @param battery the battery's voltage
     */
    public double power(double wanted, double back, double battery) {
        double power = wanted / battery;
        if (wanted * back <= 0 || Math.abs(wanted) >= Math.abs(back) || Math.abs(back) < 2 * COAST * battery) {
            owed += (READY - owed) * SOON;
            return power;
        }
        owed += 1 - wanted / back;
        if (owed >= 0.5) {
            owed -= 1;
            return floats ? -Math.signum(back) * COAST : 0;
        }
        return Math.abs(power) > COAST ? power : Math.signum(back) * COAST;
    }

    /**
     * The volts closest to {@code wanted} that push the robot no harder than it can take without tipping over.
     *
     * @param speed how fast the robot moves in this direction now
     * @param most the hardest push allowed, in volts: kA times the acceleration
     */
    public static double gently(double wanted, double speed, double kS, double kV, double most) {
        // Friction helps to slow down. Near a standstill it is on whichever side leaves more room.
        double up = kV * speed + kS * WheelSolver.smoothSign(speed / 2 + 1) + most;
        double down = kV * speed + kS * WheelSolver.smoothSign(speed / 2 - 1) - most;
        return Math.max(down, Math.min(up, wanted));
    }

    /** The volts that push the motor when it gets this power: what is left after its own. */
    public static double push(double power, double battery, double back) {
        double given = power * battery;
        return given * back > 0 && Math.abs(given) < Math.abs(back) ? 0 : given - back;
    }
}
