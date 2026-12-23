package io.github.rejatkrishnan.lodestar.mechanism;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.control.MotorDriver;
import io.github.rejatkrishnan.lodestar.dashboard.Panel;
import io.github.rejatkrishnan.lodestar.dashboard.View;
import io.github.rejatkrishnan.lodestar.hardware.Devices;
import io.github.rejatkrishnan.lodestar.hardware.MotorIO;
import io.github.rejatkrishnan.lodestar.sim.SimMotor;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.TreeMap;
import java.util.function.DoubleSupplier;

/**
 * A launcher wheel held at an exact speed.
 *
 * <p>It uses the battery voltage and a motor model, so the same RPM gives the same shot on a full
 * battery and on a tired one. After each shot it pushes at full power until the speed is back.
 *
 * <p>It works right away with a goBILDA or REV motor that has no gearbox. Run "Lodestar 5: Tune
 * Mechanisms" to measure your own wheel, which makes it faster and steadier.
 *
 * <pre>{@code
 * public final Flywheel launcher = add(new Flywheel("launcher")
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
    private double target, rpm, readySince = -1, time;
    private double power;

    // volts = kS + kV rpm + kA (rpm per second)
    private double kS, kV, kA;
    private boolean modelled;
    private double trim, angle, lastTicks, sinceRead;
    private final MotorDriver driver = new MotorDriver(true);
    private boolean slowing;
    private final boolean[] powerFlipped;

    private boolean tuningNow;
    private double testVolts;
    private int testMotor = -1;

    /** @param motorNames names from the robot configuration; the first one's encoder is used */
    public Flywheel(String... motorNames) {
        super(motorNames[0]);
        names = motorNames;
        opposed = new boolean[motorNames.length];
        powerFlipped = new boolean[motorNames.length];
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
    protected void useTuning(Map<String, Double> t) {
        reversed = t.get("reversed") > 0;
        for (int i = 0; i < names.length; i++) {
            Double flip = t.get("flip" + i);
            opposed[i] = false;
            powerFlipped[i] = flip != null && flip > 0;
        }
        maxRpm = t.get("maxRpm");
        kS = t.get("kS");
        kV = t.get("kV");
        kA = t.get("kA");
        modelled = true;
    }

    @Override
    protected Map<String, Double> tune(TuningConsole console) {
        return new FlywheelTuner(this, console).run();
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
        if (!modelled) {
            kS = 0.3;
            kV = 11.7 / maxRpm;
            kA = 0.4 * kV;
        }
        target = 0;
        trim = rpm = 0;
        angle = lastTicks = motors[0].ticks();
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
        double battery = Math.max(8, devices.voltage());
        measure(dt, battery);
        if (tuningNow) {
            send(testVolts / battery);
            return;
        }
        if (target <= 0) {
            readySince = -1;
            send(0);
            return;
        }
        double error = target - rpm;
        if (Math.abs(error) <= tolerance) {
            if (readySince < 0) readySince = time;
        } else {
            readySince = -1;
        }
        // Learn what the model misses, such as a warm motor, while the speed is close.
        if (Math.abs(error) < 0.06 * target && power < 0.98 && !coasts(battery)) {
            trim = Math.max(-2, Math.min(2, trim + kV * error * 1.5 * dt));
        }
        double volts = Math.max(1e-3, kS + kV * target + trim + Math.max(3 * kV, 10 * kA - kV) * error);
        // Brake only on the way down to a lower speed. Close to the target, friction is enough.
        slowing = -error > (slowing ? tolerance / 3 : tolerance);
        send(slowing ? driver.power(volts, kV * rpm, battery) : volts / battery);
    }

    /** With less power than the turning motor makes by itself, the hub lets it coast. */
    private boolean coasts(double battery) {
        double given = power * battery, back = kV * rpm;
        return given == 0 || given * back > 0 && Math.abs(given) < Math.abs(back);
    }

    /**
     * Works out the speed. The hub's own speed only comes in steps of about 40 RPM, so this follows the
     * encoder's position with a motor model, which is smooth and has no delay.
     */
    private void measure(double dt, double battery) {
        double perTurn = ticksPerTurn / 60;
        if (dt <= 0) return;
        double average = rpm;
        if (!tuningNow) { // follow the model through this loop, however long it was
            double against = (Math.abs(rpm) > 1 ? kS * Math.signum(rpm) : 0) + trim, after;
            if (coasts(battery)) { // only friction slows it down
                after = rpm - Math.signum(rpm) * Math.min(Math.abs(rpm), Math.max(0, against * Math.signum(rpm)) / kA * dt);
                average = (rpm + after) / 2;
            } else {
                double lasting = (power * battery - against) / kV, settling = kA / kV, faded = Math.exp(-dt / settling);
                after = lasting + (rpm - lasting) * faded;
                average = lasting + (rpm - lasting) * settling / dt * (1 - faded);
            }
            rpm = after;
        }
        angle += average * perTurn * dt;
        // Reading an encoder can take half of a loop, and the model is good enough for a few loops.
        sinceRead += dt;
        if (!tuningNow && sinceRead < (target > 0 || Math.abs(rpm) > 60 ? 0.02 : 0.1)) return;
        double ticks = motors[0].ticks(), missed = ticks - angle, rate = tuningNow ? 40 : 25;
        double k = 1 - Math.exp(-2 * rate * sinceRead);
        angle += k * missed;
        rpm += rate * rate / (2 * rate) * k * missed / perTurn;
        lastTicks = ticks;
        sinceRead = 0;
    }

    private void send(double newPower) {
        power = Math.max(-1, Math.min(1, newPower));
        for (int i = 0; i < motors.length; i++) {
            boolean on = !tuningNow || testMotor < 0 || testMotor == i;
            motors[i].setPower(!on ? 0 : powerFlipped[i] ? -power : power);
        }
    }

    // ---- For the tuner ---------------------------------------------------------------------------------

    void beginTuning() {
        tuningNow = true;
        testVolts = 0;
        testMotor = -1;
        target = 0;
    }

    void endTuning() {
        tuningNow = false;
        testMotor = -1;
        target = 0;
        brakes(false);
        send(0);
    }

    void testVolts(double volts) {
        testVolts = volts;
    }

    double testedVolts() {
        double battery = Math.max(8, devices.voltage());
        return Math.max(-battery, Math.min(battery, testVolts));
    }

    void testOnly(int motor) {
        testMotor = motor;
    }

    /** What the motors do when they get no power: brake, or coast as they do in a match. */
    void brakes(boolean on) {
        for (MotorIO each : motors) each.setBrake(on);
    }

    void flipPower(int motor) {
        powerFlipped[motor] = !powerFlipped[motor];
    }

    void flipEverything() {
        reversed = !reversed;
        for (int i = 0; i < motors.length; i++) motors[i].setReversed(reversed != opposed[i]);
        angle = lastTicks = motors[0].ticks();
        rpm = 0;
    }

    /** Turns of the wheel's shaft so far. */
    double turns() {
        return lastTicks / ticksPerTurn;
    }

    /** When {@link #turns} was read. */
    double readAt() {
        return time;
    }

    void useModel(double newS, double newV, double newA) {
        kS = newS;
        kV = newV;
        kA = newA;
        maxRpm = (12 - kS) / kV;
        modelled = true;
        trim = 0;
    }

    double tolerance() {
        return tolerance;
    }

    double maxRpm() {
        return maxRpm;
    }

    int motorCount() {
        return motors.length;
    }

    Map<String, Double> measured() {
        Map<String, Double> t = new LinkedHashMap<>();
        t.put("reversed", reversed ? 1.0 : 0.0);
        for (int i = 0; i < names.length; i++) t.put("flip" + i, powerFlipped[i] != opposed[i] ? 1.0 : 0.0);
        t.put("maxRpm", maxRpm);
        t.put("kS", kS);
        t.put("kV", kV);
        t.put("kA", kA);
        return t;
    }

    // ---- For the simulator --------------------------------------------------------------------------------

    /** Names of its motors in the robot configuration. */
    public String[] motorNames() {
        return names.clone();
    }

    /** Sets up simulated motors that match the numbers written in the code. */
    public void match(SimMotor[] sim) {
        SimMotor first = sim[0];
        first.mountedBackward = reversed;
        for (int i = 1; i < sim.length; i++) sim[i].joinShaft(first, reversed != (opposed[i] != powerFlipped[i]));
        first.freeSpeed = maxRpm * ticksPerTurn / 60;
        first.timeConstant = 0.45;
        first.friction = 0.03;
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
