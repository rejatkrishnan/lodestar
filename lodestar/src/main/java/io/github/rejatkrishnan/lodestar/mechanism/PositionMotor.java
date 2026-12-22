package io.github.rejatkrishnan.lodestar.mechanism;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.dashboard.Panel;
import io.github.rejatkrishnan.lodestar.dashboard.View;
import io.github.rejatkrishnan.lodestar.hardware.Devices;
import io.github.rejatkrishnan.lodestar.hardware.MotorIO;
import java.util.Locale;
import java.util.function.DoubleSupplier;

/**
 * A motor that moves something to an exact place and holds it: a lift, an arm or a turret.
 *
 * <pre>{@code
 * public final PositionMotor lift = add(new PositionMotor("lift")
 *         .ticksPerUnit(384.5 / 4.4)   // ticks per inch: ticks per turn / inches per turn
 *         .limits(0, 26)
 *         .speed(40, 200)              // inches per second, inches per second squared
 *         .gravity(0.10));             // power that just holds it up
 * ...
 * robot.lift.to(18)
 * }</pre>
 *
 * <p>Pick any unit you like: inches for a lift, degrees for an arm or turret. Moves speed up and slow
 * down smoothly instead of slamming.
 */
public final class PositionMotor extends Mechanism {
    private final String[] names;
    private final boolean[] opposed;
    private boolean reversed;
    private double ticksPerUnit = 1, start;
    private double min = -Double.MAX_VALUE, max = Double.MAX_VALUE;
    private double topSpeed = 20, accel = 80;
    private double gravity;
    private boolean gravityTurns;
    private String shape;
    private double tolerance = 0.5;
    private double kP = -1;

    private Devices devices;
    private MotorIO[] motors = new MotorIO[0];
    private double zeroTicks, position, speed;
    private double goal, planned, plannedSpeed;
    private double manual;
    private boolean holding, byHand;

    /** @param motorNames names from the robot configuration; the first one's encoder is used */
    public PositionMotor(String... motorNames) {
        super(motorNames[0]);
        names = motorNames;
        opposed = new boolean[motorNames.length];
    }

    /** Encoder ticks for one inch or one degree of movement. */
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
        return this;
    }

    /** Top speed and acceleration, in your unit per second and per second squared. */
    public PositionMotor speed(double fastest, double acceleration) {
        topSpeed = fastest;
        accel = acceleration;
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
    protected void connect(Devices from) {
        devices = from;
        motors = new MotorIO[names.length];
        for (int i = 0; i < names.length; i++) {
            motors[i] = from.motor(names[i]);
            motors[i].setReversed(reversed != opposed[i]);
            motors[i].setBrake(true);
        }
        zeroTicks = motors[0].ticks() - start * ticksPerUnit;
        position = goal = planned = start;
        plannedSpeed = 0;
        holding = byHand = false;
        if (kP < 0) kP = 6 / topSpeed;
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
                if (!interrupted) {
                    zeroTicks += (position - value) * ticksPerUnit;
                    position = value;
                }
                aim(position);
            }
        }.needs(this).named(name() + " home");
    }

    /** Sets where to go, without a command. */
    public void aim(double value) {
        if (!holding || byHand) {
            planned = position;
            plannedSpeed = 0;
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

    public boolean atGoal() {
        return holding && Math.abs(goal - position) <= tolerance;
    }

    @Override
    protected void update(double dt) {
        if (motors.length == 0) return;
        position = (motors[0].ticks() - zeroTicks) / ticksPerUnit;
        speed = motors[0].ticksPerSecond() / ticksPerUnit;
        double lift = gravity * (gravityTurns ? Math.cos(Math.toRadians(position)) : 1);
        double scale = 12 / Math.max(8, devices.voltage());
        if (byHand) {
            boolean blocked = (manual > 0 && position >= max) || (manual < 0 && position <= min);
            send(blocked ? lift * scale : manual + lift * scale);
            return;
        }
        if (!holding) {
            send(0);
            return;
        }
        dt = Math.min(dt, 0.05);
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
        double power = kP * (planned - position)
                + 0.12 * kP * (plannedSpeed - speed)
                + 0.5 * plannedSpeed / topSpeed
                + lift;
        send(power * scale);
    }

    private void send(double power) {
        double p = Math.max(-1, Math.min(1, power));
        for (MotorIO m : motors) m.setPower(p);
    }

    @Override
    protected void stop() {
        holding = byHand = false;
        send(0);
    }

    @Override
    protected void panel(Panel panel) {
        double low = Math.max(min, -1e5), high = Math.min(max, 1e5);
        panel.slider("Go to", low, high, () -> goal, this::aim)
                .number("Top speed", "Units per second", topSpeed * 0.05, topSpeed * 4, () -> topSpeed, v -> topSpeed = v)
                .number("Acceleration", "Units per second squared", accel * 0.05, accel * 4, () -> accel, v -> accel = v)
                .number("Gravity power", "Power that just holds it still", 0, 0.6, () -> gravity, v -> gravity = v)
                .number("Stiffness", "Power per unit of error", 0, Math.max(0.01, kP * 5), () -> kP, v -> kP = v);
    }

    @Override
    protected void view(View view) {
        view.kind = shape != null ? shape : gravityTurns ? "arm" : "lift";
        view.value = position;
        view.goal = holding ? goal : Double.NaN;
        view.low = Math.max(min, -1e5);
        view.high = Math.min(max, 1e5);
        view.ready = atGoal();
    }

    @Override
    public String status() {
        return String.format(Locale.US, "%.1f, goal %.1f", position, goal);
    }
}
