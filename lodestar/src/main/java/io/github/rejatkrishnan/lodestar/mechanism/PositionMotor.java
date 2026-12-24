package io.github.rejatkrishnan.lodestar.mechanism;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.control.MotorDriver;
import io.github.rejatkrishnan.lodestar.dashboard.Panel;
import io.github.rejatkrishnan.lodestar.dashboard.View;
import io.github.rejatkrishnan.lodestar.hardware.Devices;
import io.github.rejatkrishnan.lodestar.hardware.MotorIO;
import io.github.rejatkrishnan.lodestar.sim.SimMotor;
import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;
import java.util.function.DoubleSupplier;

/**
 * A motor that moves something to an exact place and holds it: a lift, an arm or a turret.
 *
 * <pre>{@code
 * public final PositionMotor lift = add(PositionMotor.lift("lift"));
 * ...
 * robot.lift.to(18)     // inches
 * }</pre>
 *
 * <p>Then run "Lodestar 5: Tune Mechanisms". It asks you to move the lift by hand, and measures the
 * rest. Lifts are in inches, with 0 at the bottom. Arms are in degrees, with 0 level and 90 straight up.
 * Turrets are in degrees, with 0 straight ahead and positive to the left.
 *
 * <p>You can also write the numbers yourself with {@link #ticksPerUnit}, {@link #limits}, {@link #speed}
 * and {@link #gravity}. Moves speed up and slow down smoothly instead of slamming.
 */
public final class PositionMotor extends Mechanism {
    private static final double PLAN_STEP = 0.002; // seconds

    private final String[] names;
    private final boolean[] opposed;
    private boolean reversed;
    private double ticksPerUnit, start;
    private double min = -Double.MAX_VALUE, max = Double.MAX_VALUE;
    private double topSpeed = 20, accel = 80;
    private boolean limitsWritten, speedWritten;
    private double gravity;
    private boolean gravityTurns;
    private String shape;
    private double tolerance = 0.5;
    private double kP = -1;

    // Measured by the tuner: volts = kS + kG (or kG cos) + kV speed + kA acceleration.
    private boolean modelled;
    private double kS, kG, kV, kA, delay, rate;
    private final boolean[] powerFlipped;
    private double power, battery = 12; // sent last, and the voltage then

    private Devices devices;
    private MotorIO[] motors = new MotorIO[0];
    private double zeroTicks, position, speed, time, loopTime = 0.015;
    private final MotorObserver motion = new MotorObserver();
    private final MotorDriver driver = new MotorDriver();
    private double goal, planned, plannedSpeed, speedAhead;
    private double manual;
    private boolean holding, byHand;
    private boolean homing; // looking for the end, so nobody knows yet where the limits are
    private double extra; // volts learned at rest, for friction or weight that the measurements missed

    private boolean tuningNow;
    private double testVolts = Double.NaN;
    private int testMotor = -1;

    /** @param motorNames names from the robot configuration; the first one's encoder is used */
    public PositionMotor(String... motorNames) {
        super(motorNames[0]);
        names = motorNames;
        opposed = new boolean[motorNames.length];
        powerFlipped = new boolean[motorNames.length];
    }

    /** A lift, measured in inches from the bottom. */
    public static PositionMotor lift(String... motorNames) {
        return new PositionMotor(motorNames).shownAs("lift");
    }

    /** An arm, measured in degrees: 0 is level with the floor and 90 is straight up. */
    public static PositionMotor arm(String... motorNames) {
        PositionMotor m = new PositionMotor(motorNames).shownAs("arm").tolerance(2);
        m.gravityTurns = true;
        return m;
    }

    /** A turret, measured in degrees: 0 is straight ahead and positive is to the left. */
    public static PositionMotor turret(String... motorNames) {
        return new PositionMotor(motorNames).shownAs("turret").tolerance(1.5);
    }

    /** Encoder ticks for one inch or one degree of movement. The tuner measures this for you. */
    public PositionMotor ticksPerUnit(double value) {
        ticksPerUnit = value;
        return this;
    }

    public PositionMotor reversed() {
        reversed = true;
        return this;
    }

    /** The motor at this position in the list (0 is the first) faces the other way. */
    public PositionMotor opposed(int index) {
        opposed[index] = true;
        return this;
    }

    /** Where it is when INIT is pressed. The default is 0. */
    public PositionMotor startsAt(double value) {
        start = value;
        return this;
    }

    /** It will never be sent outside these positions. */
    public PositionMotor limits(double lowest, double highest) {
        min = lowest;
        max = highest;
        limitsWritten = true;
        return this;
    }

    /** Top speed and acceleration, in your unit per second and per second squared. Leave it out to go as fast as the motor can. */
    public PositionMotor speed(double fastest, double acceleration) {
        topSpeed = fastest;
        accel = acceleration;
        speedWritten = true;
        return this;
    }

    /** Power that just holds the mechanism still against gravity. For a lift. */
    public PositionMotor gravity(double power) {
        gravity = power;
        gravityTurns = false;
        return this;
    }

    /** Power that just holds an arm level. The unit must be degrees, with 0 meaning horizontal. */
    public PositionMotor armGravity(double powerWhenLevel) {
        gravity = powerWhenLevel;
        gravityTurns = true;
        return this;
    }

    /** Draws it on the dashboard as a "lift", an "arm" or a "turret". */
    public PositionMotor shownAs(String newShape) {
        shape = newShape;
        return this;
    }

    /** How close counts as arrived. The default is 0.5. */
    public PositionMotor tolerance(double value) {
        tolerance = value;
        return this;
    }

    /** Power per unit of error. Leave it out to get a sensible value from {@link #speed}. */
    public PositionMotor stiffness(double powerPerUnit) {
        kP = powerPerUnit;
        return this;
    }

    @Override
    protected void useTuning(Map<String, Double> t) {
        reversed = t.get("reversed") > 0;
        for (int i = 0; i < names.length; i++) {
            Double flip = t.get("flip" + i);
            opposed[i] = false;
            powerFlipped[i] = flip != null && flip > 0;
        }
        ticksPerUnit = t.get("ticksPerUnit");
        start = t.get("start");
        if (limitsWritten) {
            min = Math.max(min, t.get("low"));
            max = Math.min(max, t.get("high"));
        } else {
            min = t.get("low");
            max = t.get("high");
        }
        topSpeed = speedWritten ? Math.min(topSpeed, t.get("topSpeed")) : t.get("topSpeed");
        accel = speedWritten ? Math.min(accel, t.get("acceleration")) : t.get("acceleration");
        useModel(t.get("kS"), t.get("kG"), t.get("kV"), t.get("kA"), t.get("delay"));
        rate = t.get("rate");
    }

    @Override
    protected Map<String, Double> tune(TuningConsole console) {
        return new PositionMotorTuner(this, console).run();
    }

    @Override
    protected void connect(Devices from) {
        devices = from;
        motors = new MotorIO[names.length];
        for (int i = 0; i < names.length; i++) {
            motors[i] = from.motor(names[i]);
            motors[i].setReversed(reversed != opposed[i]);
            motors[i].setBrake(true);
        }
        zeroTicks = motors[0].ticks() - start * unit();
        time = from.clock().seconds();
        position = goal = planned = start;
        plannedSpeed = speedAhead = extra = 0;
        motion.reset(time, position);
        holding = byHand = false;
        if (isSetUp() && !modelled && !speedWritten) {
            // Its numbers were written by hand, but not how fast it may go. That depends on the motor.
            topSpeed = 0.7 * motors[0].topTicksPerSecond() / Math.abs(ticksPerUnit);
            accel = 4 * topSpeed;
        }
        if (kP < 0 && isSetUp()) kP = 6 / topSpeed;
    }

    /** False until it has been tuned or given {@link #ticksPerUnit}. Until then it will not move. */
    public boolean isSetUp() {
        return ticksPerUnit != 0;
    }

    private double unit() {
        return ticksPerUnit == 0 ? 1 : ticksPerUnit;
    }

    /** Moves to a position and finishes when it gets there. It keeps holding afterward. */
    public Command to(double value) {
        return to(() -> value, false).named(name() + " to " + value);
    }

    /** Keeps following a changing position, such as a turret aiming at a goal, until stopped. */
    public Command follow(DoubleSupplier value) {
        return to(value, true).named(name() + " follow");
    }

    private Command to(DoubleSupplier value, boolean forever) {
        return new Command() {
            @Override
            protected void start() {
                aim(value.getAsDouble());
            }

            @Override
            protected void run() {
                if (forever) aim(value.getAsDouble());
            }

            @Override
            protected boolean isDone() {
                return !forever && atGoal();
            }
        }.needs(this);
    }

    /** Drives it by hand from -1 to 1, such as from a joystick. It holds where you let go. */
    public Command manual(DoubleSupplier power) {
        return new Command() {
            @Override
            protected void run() {
                byHand = true;
                manual = power.getAsDouble();
            }

            @Override
            protected void end(boolean interrupted) {
                aim(position);
            }
        }.needs(this).named(name() + " manual");
    }

    /**
     * Pushes gently against a hard stop until it stops moving, then calls that place {@code value}.
     * Use it to zero a lift that may not have started at the bottom.
     */
    public Command homeAgainstStop(double power, double value) {
        return new Command() {
            private double still;

            @Override
            protected void start() {
                still = 0;
                homing = true;
            }

            @Override
            protected void run() {
                byHand = true;
                manual = power;
                if (elapsed() < 0.25 || Math.abs(speed) > topSpeed * 0.02) still = elapsed();
            }

            @Override
            protected boolean isDone() {
                return elapsed() - still > 0.2;
            }

            @Override
            protected void end(boolean interrupted) {
                homing = false;
                if (!interrupted) {
                    zeroTicks += (position - value) * unit();
                    position = value;
                    motion.reset(time, position);
                }
                aim(position);
            }
        }.needs(this).named(name() + " home");
    }

    /** Sets where to go, without a command. */
    public void aim(double value) {
        if (!holding || byHand) {
            planned = position;
            plannedSpeed = speedAhead = 0;
        }
        goal = Math.max(min, Math.min(max, value));
        holding = true;
        byHand = false;
    }

    public double position() {
        return position;
    }

    public double goal() {
        return goal;
    }

    public double lowest() {
        return min;
    }

    public double highest() {
        return max;
    }

    /** Units per second. */
    public double speed() {
        return speed;
    }

    public boolean atGoal() {
        return !isSetUp() || holding && Math.abs(goal - position) <= tolerance;
    }

    private double gravityShape() {
        return gravityShape(position);
    }

    @Override
    protected void update(double dt) {
        if (motors.length == 0) return;
        position = (motors[0].ticks() - zeroTicks) / unit();
        speed = motors[0].ticksPerSecond() / unit();
        double now = devices.clock().seconds();
        dt = now - time;
        time = now;
        loopTime += 0.05 * (Math.min(dt, 0.1) - loopTime);
        if (modelled) {
            if (motors[0].readOnTime()) motion.read(motors[0].readAt(), position);
            motion.lookAhead(time + delay); // to the moment when this loop's power reaches the motor
        }
        double battery = Math.max(8, devices.voltage());
        if (tuningNow && !Double.isNaN(testVolts)) {
            send(testVolts, battery);
            return;
        }
        double hold = modelled ? kG * gravityShape() : 12 * gravity * gravityShape();
        if (byHand) {
            boolean blocked = !homing && (manual > 0 && position >= max || manual < 0 && position <= min);
            drive((blocked ? 0 : manual * battery) + hold, hold, battery, motion.soonSpeed);
            return;
        }
        if (!holding || !isSetUp()) {
            send(0, battery);
            return;
        }
        dt = Math.min(dt, 0.1);
        advancePlan(dt);
        double pushing = plannedPush(dt);
        double volts, willMove = speed;
        if (modelled) {
            // Correct like a spring and damper that fit the model. This power works for a whole loop, and all the time it changes what
            // is wrong. So it is the one that corrects like that on average, and not one that only fits its first moment.
            double spring = kA * rate * rate + 0.6 * kV * rate, damper = Math.max(2 * rate * kA, kV), half = loopTime / 2;
            double slower = plannedSpeed - pushing * half - motion.soonSpeed; // than planned, when the power begins to work
            double behind = planned - (plannedSpeed - pushing * half / 2) * half - motion.soon + slower * half; // in the middle
            double faster = (spring * behind + damper * slower) / (kA + damper * half + spring * half * half / 2);
            willMove = plannedSpeed - slower + faster * half;
            double friction = plannedSpeed != 0 ? Math.signum(plannedSpeed)
                    : Math.max(-1, Math.min(1, behind / (0.2 * tolerance)));
            learnExtra(spring, dt);
            volts = kA * (pushing + faster) + kV * willMove + 0.9 * kS * friction + hold + extra;
        } else {
            learnExtra(12 * kP, dt);
            volts = 12 * (kP * (planned - position) + 0.12 * kP * (plannedSpeed - speed)
                    + 0.5 * plannedSpeed / topSpeed) + hold + extra;
        }
        drive(volts, hold, battery, willMove);
    }

    /** Sends power that pushes it like these volts would, also when that means to brake gently. */
    private void drive(double volts, double hold, double battery, double willMove) {
        // Numbers written by hand say little about the motor, so then this only keeps a load from dropping.
        double back = modelled ? kV * willMove : hold * speed < 0 ? 6 * speed / topSpeed : 0;
        send(driver.power(volts, back, battery) * battery, battery);
    }

    /** Stuck just short of the goal? Then push a little harder, bit by bit, until it gets there. */
    private void learnExtra(double spring, double dt) {
        double missing = goal - position;
        // As long as nobody has tuned it, this also has to find out how heavy it is.
        double slowly = modelled ? tolerance : 5 * tolerance, most = modelled ? 2 : 4;
        if (planned != goal) {
            extra *= Math.exp(-5 * dt);
        } else if (modelled && missing * extra < 0) {
            extra = 0; // it went past, so that was too much
        } else if (Math.abs(missing) > 0.5 * tolerance && Math.abs(speed) < slowly) {
            extra = Math.max(-most, Math.min(most, extra + 3 * spring * missing * dt));
        }
    }

    /** Moves the planned position toward the goal at a speed it can follow and stop from. */
    private void advancePlan(double dt) {
        for (double t = dt; t > 1e-9; t -= PLAN_STEP) stepPlan(Math.min(t, PLAN_STEP));
    }

    private void stepPlan(double dt) {
        double left = goal - planned;
        double fastest = Math.min(topSpeed, Math.sqrt(2 * accel * Math.abs(left)));
        double want = Math.signum(left) * fastest;
        double change = accel * dt;
        plannedSpeed += Math.max(-change, Math.min(change, want - plannedSpeed));
        if (Math.abs(left) <= Math.abs(plannedSpeed) * dt || Math.abs(left) < 1e-6) {
            planned = goal;
            plannedSpeed = 0;
        } else {
            planned += plannedSpeed * dt;
        }
    }

    /** The acceleration the plan asks for, averaged over the time this power will be in charge. */
    private double plannedPush(double dt) {
        double nowPlanned = planned, nowSpeed = plannedSpeed, last = speedAhead;
        advancePlan(loopTime / 2);
        speedAhead = plannedSpeed;
        planned = nowPlanned;
        plannedSpeed = nowSpeed;
        return dt > 0 ? (speedAhead - last) / dt : 0;
    }

    private void send(double volts, double batteryNow) {
        battery = batteryNow;
        double p = Math.max(-1, Math.min(1, volts / battery));
        power = p;
        if (modelled) motion.sent(time, p * battery, kG * gravityShape() + extra);
        for (int i = 0; i < motors.length; i++) {
            boolean on = !tuningNow || testMotor < 0 || testMotor == i;
            motors[i].setPower(!on ? 0 : powerFlipped[i] ? -p : p);
        }
    }

    // ---- For the tuner ---------------------------------------------------------------------------------

    void beginTuning() {
        tuningNow = true;
        testVolts = 0;
        testMotor = -1;
        holding = byHand = false;
        for (int i = 0; i < motors.length; i++) {
            powerFlipped[i] = false;
            motors[i].setReversed(false);
            motors[i].setBrake(false); // so it can be moved by hand
        }
        reversed = false;
        java.util.Arrays.fill(opposed, false);
    }

    void endTuning() {
        tuningNow = false;
        testMotor = -1;
        holding = false;
        send(0, 12);
    }

    double rawTicks() {
        return motors[0].ticks();
    }

    /** Writes down what the last loop read and then sent. */
    void record(MotorFit fit) {
        if (motors[0].readOnTime()) fit.read(motors[0].readAt(), position, gravityShape());
        fit.sent(time, testedVolts());
    }

    /** Positions follow from here on. If the encoder counts down when it should count up, turn it around. */
    void useGeometry(double newUnit, double newZero, double low, double high, double newStart) {
        if (newUnit < 0) {
            reversed = true;
            for (MotorIO each : motors) each.setReversed(true);
            newUnit = -newUnit;
            newZero = -newZero;
        }
        for (MotorIO each : motors) each.setBrake(true);
        ticksPerUnit = newUnit;
        zeroTicks = newZero;
        min = low;
        max = high;
        start = newStart + 0.0; // so that -0.0 becomes 0.0
        position = (motors[0].ticks() - zeroTicks) / unit();
    }

    void flipPower(int motor) {
        powerFlipped[motor] = !powerFlipped[motor];
    }

    void testOnly(int motor) {
        testMotor = motor;
    }

    void testVolts(double volts) {
        testVolts = volts;
        if (!Double.isNaN(volts)) holding = false;
    }

    double testedVolts() {
        double battery = Math.max(8, devices.voltage());
        return Math.max(-battery, Math.min(battery, testVolts));
    }

    double gravityShape(double at) {
        return "turret".equals(shape) ? 0 : gravityTurns ? Math.cos(Math.toRadians(at)) : 1;
    }

    double gravityVolts() {
        return kG * gravityShape();
    }

    void useModel(double newS, double newG, double newV, double newA, double newDelay) {
        kS = newS;
        kG = newG;
        kV = newV;
        kA = newA;
        delay = newDelay;
        modelled = true;
        motion.useModel(kS, kV, kA, delay);
        motion.reset(time, position);
        if (rate <= 0) rate = 6;
    }

    void useLimits(double fastest, double acceleration) {
        topSpeed = fastest;
        accel = acceleration;
    }

    /** Starts and stops more softly, for a mechanism that swings past its goal. */
    void gentler() {
        topSpeed *= 0.9;
        accel *= 0.7;
    }

    /** How quickly errors fade, per second. */
    void useStiffness(double newRate) {
        rate = newRate;
    }

    double stiffnessRate() {
        return rate;
    }

    double topSpeed() {
        return topSpeed;
    }

    double oneTick() {
        return 1 / unit();
    }

    double closeEnough() {
        return Math.max(tolerance, 2 * oneTick());
    }

    int motorCount() {
        return motors.length;
    }

    String motorName(int i) {
        return names[i];
    }

    String shape() {
        return shape != null ? shape : gravityTurns ? "arm" : "lift";
    }

    Map<String, Double> measured() {
        Map<String, Double> t = new LinkedHashMap<>();
        t.put("reversed", reversed ? 1.0 : 0.0);
        for (int i = 0; i < names.length; i++) t.put("flip" + i, powerFlipped[i] ? 1.0 : 0.0);
        t.put("ticksPerUnit", ticksPerUnit);
        t.put("start", start);
        t.put("low", min);
        t.put("high", max);
        t.put("topSpeed", topSpeed);
        t.put("acceleration", accel);
        t.put("kS", kS);
        t.put("kG", kG);
        t.put("kV", kV);
        t.put("kA", kA);
        t.put("delay", delay);
        t.put("rate", rate);
        return t;
    }

    // ---- For the simulator --------------------------------------------------------------------------------

    /** Names of its motors in the robot configuration. */
    public String[] motorNames() {
        return names.clone();
    }

    /** Stands in for the tuner in the simulator, so that a mechanism nobody has tuned yet still moves. */
    public void guessNumbers() {
        if (isSetUp()) return;
        boolean lift = shape().equals("lift"), arm = shape().equals("arm");
        ticksPerUnit = lift ? 100 : 6;
        if (!limitsWritten) {
            min = lift ? 0 : arm ? -30 : -150;
            max = lift ? 26 : arm ? 120 : 150;
        }
        if (!speedWritten) {
            topSpeed = lift ? 40 : 240;
            accel = lift ? 200 : 900;
        }
        if (gravity == 0 && !shape().equals("turret")) gravity = 0.1;
        if (kP < 0) kP = 6 / topSpeed;
    }

    /** Sets up simulated motors that match the numbers written in the code. */
    public void match(SimMotor[] sim) {
        SimMotor first = sim[0];
        first.mountedBackward = reversed;
        for (int i = 1; i < sim.length; i++) sim[i].joinShaft(first, reversed != (opposed[i] != powerFlipped[i]));
        double size = isSetUp() ? unit() : first.freeSpeed / ("lift".equals(shape()) ? 45 : 400);
        first.lowestTicks = (Math.max(min, "lift".equals(shape()) ? 0 : -200) - start) * size;
        first.highestTicks = (Math.min(max, "lift".equals(shape()) ? 30 : 200) - start) * size;
        first.pull = modelled ? kG / 12 : gravity != 0 ? gravity : "turret".equals(shape()) ? 0 : 0.08;
        first.friction = 0.03;
        if (gravityTurns) first.turnsLikeAnArm(size, start);
    }

    @Override
    protected void stop() {
        holding = byHand = false;
        send(0, 12);
    }

    @Override
    protected void panel(Panel panel) {
        double low = Math.max(min, -1e5), high = Math.min(max, 1e5);
        if (!isSetUp()) return;
        panel.slider("Go to", low, high, () -> goal, this::aim)
                .number("Top speed", "Units per second", topSpeed * 0.05, topSpeed * 4, () -> topSpeed, v -> topSpeed = v)
                .number("Acceleration", "Units per second squared", accel * 0.05, accel * 4, () -> accel, v -> accel = v)
                .number("Arrived within", "How close counts as there", tolerance * 0.1, tolerance * 5,
                        () -> tolerance, v -> tolerance = v);
        if (modelled) {
            panel.number("Gravity volts", "Volts that just hold it up", kG - 2, kG + 2, () -> kG, v -> kG = v)
                    .number("Stiffness", "Higher corrects harder. Lower it if it shakes", 1, 40, () -> rate, v -> rate = v);
        } else {
            panel.number("Gravity power", "Power that just holds it up", 0, 0.6, () -> gravity, v -> gravity = v)
                    .number("Stiffness", "Power per unit of error", 0, Math.max(0.01, kP * 5), () -> kP, v -> kP = v);
        }
    }

    @Override
    protected void view(View view) {
        view.kind = shape();
        view.value = position;
        view.goal = holding ? goal : Double.NaN;
        view.power = power;
        view.low = Math.max(min, -1e5);
        view.high = Math.min(max, 1e5);
        view.ready = atGoal();
    }

    @Override
    public double load() {
        double back = modelled ? kV * speed : 8 * speed / topSpeed;
        return motors.length * Math.max(0, power * MotorDriver.push(power, battery, back));
    }

    @Override
    public String status() {
        if (!isSetUp()) return "NOT SET UP. Run Lodestar 5: Tune Mechanisms";
        return String.format(Locale.US, "%.1f, goal %.1f", position, goal);
    }
}
