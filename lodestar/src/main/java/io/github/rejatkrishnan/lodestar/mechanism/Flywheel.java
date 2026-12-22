package io.github.rejatkrishnan.lodestar.mechanism;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.dashboard.Panel;
import io.github.rejatkrishnan.lodestar.dashboard.View;
import io.github.rejatkrishnan.lodestar.hardware.Devices;
import io.github.rejatkrishnan.lodestar.hardware.MotorIO;
import java.util.Map;
import java.util.TreeMap;
import java.util.function.DoubleSupplier;

/**
 * A launcher wheel held at an exact speed.
 *
 * <p>It uses the battery voltage and a motor model, so the same RPM gives the same shot on a full
 * battery and on a tired one. The model corrects itself while the wheel spins at a steady speed, so
 * there is nothing to tune. After each shot it pushes at full power until the speed is back.
 *
 * <pre>{@code
 * public final Flywheel launcher = add(new Flywheel("launcher").maxRpm(6000).ticksPerTurn(28)
 *         .shot(30, 2600)      // from 30 inches away, 2600 RPM
 *         .shot(60, 3400));
 * ...
 * robot.launcher.spinUp(2600)                          // finishes when up to speed
 * robot.launcher.trackDistance(() -> distanceToHive)   // keeps the right speed as you drive
 * }</pre>
 */
public final class Flywheel extends Mechanism {
    private final String[] names;
    private boolean reversed;
    private boolean[] opposed;
    private double maxRpm = 6000, ticksPerTurn = 28;
    private double tolerance = 60;
    private final TreeMap<Double, Double> shots = new TreeMap<>();

    private Devices devices;
    private MotorIO[] motors = new MotorIO[0];
    private double target, rpm, voltsPerRpm, readySince = -1, time;
    private double power;

    /** @param motorNames names from the robot configuration; the first one's encoder is used */
    public Flywheel(String... motorNames) {
        super(motorNames[0]);
        names = motorNames;
        opposed = new boolean[motorNames.length];
    }

    /** Top speed of the wheel's motor at 12 V. The default is 6000, a goBILDA or REV motor with no gearbox. */
    public Flywheel maxRpm(double value) {
        maxRpm = value;
        return this;
    }

    /** Encoder ticks in one turn of the output shaft. The default is 28, a motor with no gearbox. */
    public Flywheel ticksPerTurn(double value) {
        ticksPerTurn = value;
        return this;
    }

    /** Spins the wheel the other way. */
    public Flywheel reversed() {
        reversed = true;
        return this;
    }

    /** The motor at this position in the list (0 is the first) faces the other way. */
    public Flywheel opposed(int index) {
        opposed[index] = true;
        return this;
    }

    /** How close to the target speed counts as ready. The default is 60 RPM. */
    public Flywheel tolerance(double rpmError) {
        tolerance = rpmError;
        return this;
    }

    /** Records that a shot from {@code inches} away needs {@code atRpm}. Speeds in between are blended. */
    public Flywheel shot(double inches, double atRpm) {
        shots.put(inches, atRpm);
        return this;
    }

    @Override
    protected void connect(Devices from) {
        devices = from;
        motors = new MotorIO[names.length];
        for (int i = 0; i < names.length; i++) {
            motors[i] = from.motor(names[i]);
            motors[i].setReversed(reversed != opposed[i]);
            motors[i].setBrake(false);
        }
        voltsPerRpm = 12 / maxRpm;
        target = 0;
        readySince = -1;
    }

    /** Sets the speed and finishes at once. The wheel keeps spinning. */
    public Command spin(double atRpm) {
        return command("spin", () -> target = atRpm);
    }

    /** Sets the speed and finishes when the wheel has reached it. The wheel keeps spinning. */
    public Command spinUp(double atRpm) {
        return new Command() {
            @Override
            protected void start() {
                target = atRpm;
                readySince = -1;
            }

            @Override
            protected boolean isDone() {
                return ready();
            }
        }.needs(this).named(name() + " spin up");
    }

    /** Keeps the wheel at the right speed for a changing distance, using the {@link #shot} table. */
    public Command trackDistance(DoubleSupplier inches) {
        if (shots.isEmpty()) {
            throw new IllegalStateException("Add at least one .shot(inches, rpm) to \"" + name() + "\" first");
        }
        return new Command() {
            @Override
            protected void run() {
                target = rpmFor(inches.getAsDouble());
            }
        }.needs(this).named(name() + " track distance");
    }

    /** Switches the wheel off and lets it coast. */
    public Command off() {
        return command("off", () -> target = 0);
    }

    /** The speed from the {@link #shot} table for a distance. */
    public double rpmFor(double inches) {
        Map.Entry<Double, Double> below = shots.floorEntry(inches), above = shots.ceilingEntry(inches);
        if (below == null) return above.getValue();
        if (above == null) return below.getValue();
        double span = above.getKey() - below.getKey();
        if (span < 1e-9) return below.getValue();
        return below.getValue() + (above.getValue() - below.getValue()) * (inches - below.getKey()) / span;
    }

    /** Sets the speed directly, without a command. */
    public void set(double atRpm) {
        target = atRpm;
    }

    /** True when the wheel has been at its target speed for a moment. */
    public boolean ready() {
        return target > 0 && readySince >= 0 && time - readySince >= 0.05;
    }

    public double rpm() {
        return rpm;
    }

    public double targetRpm() {
        return target;
    }

    @Override
    protected void update(double dt) {
        time += dt;
        if (motors.length == 0) return;
        rpm = motors[0].ticksPerSecond() / ticksPerTurn * 60;
        if (target <= 0) {
            readySince = -1;
            send(0);
            return;
        }
        double volts = Math.max(8, devices.voltage());
        double error = target - rpm;
        if (Math.abs(error) <= tolerance) {
            if (readySince < 0) readySince = time;
        } else {
            readySince = -1;
        }
        // Learn the true volts per RPM whenever the speed is close and the motor is not flat out.
        if (Math.abs(error) < 0.06 * target && rpm > 300 && Math.abs(power) < 0.98) {
            voltsPerRpm += error / target * voltsPerRpm * Math.min(1, 1.6 * dt);
            voltsPerRpm = Math.max(6 / maxRpm, Math.min(24 / maxRpm, voltsPerRpm));
        }
        double command = voltsPerRpm * target + error * 12 / maxRpm * 6;
        send(Math.max(0, Math.min(1, command / volts)));
    }

    private void send(double newPower) {
        power = newPower;
        for (MotorIO m : motors) m.setPower(newPower);
    }

    @Override
    protected void stop() {
        target = 0;
        send(0);
    }

    @Override
    protected void panel(Panel panel) {
        panel.slider("Speed", 0, maxRpm, () -> target, this::set);
        for (Double inches : shots.keySet()) {
            panel.number("RPM from " + Math.round(inches * 10) / 10.0 + " in", 0, maxRpm,
                    () -> shots.get(inches), v -> shots.put(inches, v));
        }
        panel.number("Ready within", "RPM from the target that counts as ready", 5, 500,
                () -> tolerance, v -> tolerance = v);
        panel.button("Off", this::off);
    }

    @Override
    protected void view(View view) {
        view.kind = "wheel";
        view.value = rpm;
        view.goal = target;
        view.high = maxRpm;
        view.power = power;
        view.ready = ready();
    }

    @Override
    public String status() {
        return Math.round(rpm) + " of " + Math.round(target) + " rpm" + (ready() ? ", ready" : "");
    }
}
