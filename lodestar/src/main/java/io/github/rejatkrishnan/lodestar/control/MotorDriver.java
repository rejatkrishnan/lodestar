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
 * wants to stop has gone too far. Only a tiny correction has to wait until it is worth a brake: at full speed, a brake is almost as
 * much as the tires can hold.
 *
 * <p>Make one of these for each motor. The motor has to be set to brake when it gets no power.
 */
public final class MotorDriver {
    /** Enough for the hub to count as power, and not nearly enough to turn anything. */
    private static final double COAST = 0.02;

    /** When it pushes again, it gets so much closer to that in each loop. */
    private static final double SOON = 0.4;

    private final double ready; // as long as the motor pushes, so much of a brake counts as owed already
    private double owed; // braking still to be done, in loops

    /** One for a mechanism. It brakes at once, unless that takes less than a tenth of a brake. */
    public MotorDriver() {
        this(0.4);
    }

    private MotorDriver(double ready) {
        this.ready = ready;
    }

    /**
     * Four for the drive wheels. A robot at full speed corrects something in every loop, and most of that is tiny. If its wheels braked at
     * once for that, they would twitch all the time.
     */
    public static MotorDriver[] forWheels() {
        MotorDriver[] all = new MotorDriver[4];
        for (int i = 0; i < 4; i++) all[i] = new MotorDriver(0.2);
        return all;
    }

    /**
     * Four for plain wheels with a motor each. The two motors on a side always have to do the same, so they take turns with their brakes:
     * the back one is half a brake behind the front one. That jolts the robot half as hard, and begins just as soon.
     */
    static MotorDriver[] inPairs() {
        MotorDriver[] all = new MotorDriver[4];
        for (int i = 0; i < 4; i++) all[i] = new MotorDriver(i < 2 ? 0.35 : -0.15);
        return all;
    }

    /**
     * @param wanted the volts the controller wants
     * @param back the volts the motor makes by itself at its present speed
     * @param battery the battery's voltage
     */
    public double power(double wanted, double back, double battery) {
        double power = wanted / battery;
        if (wanted * back <= 0 || Math.abs(wanted) >= Math.abs(back) || Math.abs(back) < 2 * COAST * battery) {
            owed += (ready - owed) * SOON;
            return power;
        }
        owed += 1 - wanted / back;
        if (owed >= 0.5) {
            owed -= 1;
            return 0;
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

    /** The volts that push the motor when it gets this power: what is left after its own. NaN stands for a motor that is off. */
    public static double push(double power, double battery, double back) {
        double given = power * battery;
        return Double.isNaN(power) || given * back > 0 && Math.abs(given) < Math.abs(back) ? 0 : given - back;
    }
}
