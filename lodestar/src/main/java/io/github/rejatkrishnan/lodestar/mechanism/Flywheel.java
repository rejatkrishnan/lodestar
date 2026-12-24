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
 * <p>It works right away with a goBILDA or REV motor that has no gearbox, and finds out how heavy the
 * wheel is when it first speeds up. Run "Lodestar 5: Tune Mechanisms" to measure its friction and top speed too.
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
    private double target, rpm, readySince = -1;
    private double power, battery = 12;

    // volts = kS + kV rpm + kA (rpm per second)
    private double kS, kV, kA;
    private double delay = 0.012; // seconds until a new power reaches the motor
    private boolean modelled;
    private double trim, angle, lastTicks;
    private double time, readAt; // the model has come this far, and the encoder was read then
    private double loopTime = 0.01; // on average
    private final double[] sentAt = new double[16], sentPower = new double[16];
    private int sent;
    private int oddSide; // the last reading was well above (1) or below (-1) what the model expected
    private double usual; // the speed over the last moment
    private double startedAt = -1, ticksThen, voltSeconds; // when it began to speed up from rest, for its weight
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
        if (t.containsKey("delay")) delay = t.get("delay"); // older files don't have it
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
        target = power = 0;
        trim = rpm = 0;
        sent = 0;
        angle = lastTicks = motors[0].ticks();
        time = readAt = motors[0].readAt();
        startedAt = -1;
        usual = oddSide = 0;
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
        if (motors.length == 0) return;
        battery = Math.max(8, devices.voltage());
        double now = devices.clock().seconds();
        loopTime += 0.05 * (Math.min(now - time, 0.1) - loopTime);
        measure(now);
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
        // This power works for a whole loop. So push as hard as makes the error shrink by the right share until the next one.
        double settling = kA / kV, faded = Math.exp(-loopTime / settling);
        double firmness = kV * (faded - Math.exp(-Math.max(4 / settling, 14) * loopTime)) / (1 - faded);
        // Learn what the model misses, such as a warm motor. While the speed still changes there is nothing to learn from.
        usual += (rpm - usual) * (1 - Math.exp(-dt / 0.15));
        boolean calm = Math.abs(rpm - usual) < 0.006 * target && Math.abs(error) < 0.1 * target;
        if (calm && power < 0.98 && !coasts()) {
            trim = Math.max(-2, Math.min(2, trim + (firmness + kV) * error * Math.min(dt, 0.05)));
        }
        double soon = rpmAt(time + delay);
        double volts = Math.max(1e-3, kS + kV * target + trim + firmness * (target - soon));
        // Brake only on the way down to a lower speed. Close to the target, friction is enough.
        slowing = soon - target > (slowing ? tolerance / 3 : tolerance);
        if (!modelled && power == 0 && Math.abs(rpm) < 60) {
            startedAt = time;
            ticksThen = lastTicks;
            voltSeconds = 0;
        }
        send(slowing ? driver.power(volts, kV * soon, battery) : volts / battery);
    }

    private boolean coasts() {
        return coasts(power);
    }

    /** With less power than the turning motor makes by itself, the hub lets it coast. */
    private boolean coasts(double at) {
        double given = at * battery, back = kV * rpm;
        return given == 0 || given * back > 0 && Math.abs(given) < Math.abs(back);
    }

    /** The speed it will have at this moment. */
    private double rpmAt(double moment) {
        double nowTime = time, nowAngle = angle, nowRpm = rpm, nowVoltSeconds = voltSeconds;
        follow(moment);
        double then = rpm;
        time = nowTime;
        angle = nowAngle;
        rpm = nowRpm;
        voltSeconds = nowVoltSeconds;
        return then;
    }

    /** Follows the model until this moment, however long that is, with the power that reaches the motor on the way. */
    private void follow(double until) {
        double perTurn = ticksPerTurn / 60;
        int next = Math.max(0, sent - sentAt.length + 1);
        while (next < sent && sentAt[next % sentAt.length] + delay <= time) next++;
        while (time < until) {
            double end = next < sent ? Math.min(until, sentAt[next % sentAt.length] + delay) : until, dt = end - time;
            double given = next > 0 ? sentPower[(next - 1) % sentAt.length] : 0;
            double against = (Math.abs(rpm) > 1 ? kS * Math.signum(rpm) : 0) + trim, average, after;
            if (coasts(given)) { // only friction slows it down
                after = rpm - Math.signum(rpm) * Math.min(Math.abs(rpm), Math.max(0, against * Math.signum(rpm)) / kA * dt);
                average = (rpm + after) / 2;
            } else {
                double lasting = (given * battery - against) / kV, settling = kA / kV, faded = Math.exp(-dt / settling);
                after = lasting + (rpm - lasting) * faded;
                average = lasting + (rpm - lasting) * settling / dt * (1 - faded);
            }
            rpm = after;
            angle += average * perTurn * dt;
            voltSeconds += given * battery * dt;
            time = end;
            next++;
        }
    }

    /**
     * Works out the speed. The hub's own speed only comes in steps of about 40 RPM, so this follows the
     * encoder's position with a motor model, which is smooth and has no delay.
     */
    private void measure(double now) {
        double perTurn = ticksPerTurn / 60, dt = now - time;
        if (dt <= 0) return;
        if (tuningNow) { // nothing is known about it yet
            angle += rpm * perTurn * dt;
            time = now;
        } else {
            follow(now);
        }
        // Reading an encoder can take half of a loop, and the model is good enough for a few loops.
        if (!tuningNow && time - readAt < (target > 0 || Math.abs(rpm) > 60 ? 0.02 : 0.1)) return;
        double ticks = motors[0].ticks(), read = motors[0].readAt();
        if (!motors[0].readOnTime()) return; // a millisecond is more than a tick, so rather ask again in the next loop
        double missed = ticks - angle - rpm * perTurn * (read - time);
        double rate = tuningNow ? 40 : 25;
        if (!tuningNow) {
            // One odd reading is mostly a hub that took long to answer. Two in a row are real: after a launch, follow quickly.
            double most = 1 + 0.001 * Math.abs(rpm) * perTurn;
            int side = missed > most ? 1 : missed < -most ? -1 : 0;
            if (side == 0 || oddSide == 0) missed = Math.max(-most, Math.min(most, missed));
            else if (side < 0 && oddSide < 0) rate = 80;
            oddSide = side;
        }
        double since = read - readAt, k = 1 - Math.exp(-2 * rate * since);
        angle += k * missed;
        rpm += Math.min(rate / 2 * k, 1 / since) * missed / perTurn; // it has been wrong since the last reading at most
        lastTicks = ticks;
        readAt = read;
        if (startedAt >= 0) weigh();
    }

    /**
     * How a wheel speeds up from rest shows how heavy it is. So it works well even when nobody has tuned it. What the volts
     * did not spend on friction and speed went into speeding it up. Added up over time, that is kA times rpm.
     */
    private void weigh() {
        if (Math.abs(lastTicks - ticksThen) < 2) { // it does not turn yet, or something blocks it
            startedAt = readAt;
            voltSeconds = power * battery * (time - readAt);
            return;
        }
        double speed = motors[0].ticksPerSecond() / ticksPerTurn * 60;
        if (speed > 800 && !coasts()) {
            double late = time - readAt + 0.025, seconds = time - startedAt - late; // that speed is an average over 50 ms
            double turned = (lastTicks - ticksThen) / ticksPerTurn - speed / 60 * 0.025;
            double weight = (voltSeconds - power * battery * late - kS * seconds - kV * 60 * turned) / speed;
            kA = Math.max(0.1 * kV, Math.min(3 * kV, weight));
        }
        if (speed > 0.9 * target || coasts()) startedAt = -1; // it has arrived
    }

    private void send(double newPower) {
        power = Math.max(-1, Math.min(1, newPower));
        if (sent == 0 || power != sentPower[(sent - 1) % sentAt.length]) {
            sentAt[sent % sentAt.length] = time;
            sentPower[sent++ % sentAt.length] = power;
        }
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

    /** Writes down what the last loop read and then sent, so that speeds come out in RPM. */
    void record(MotorFit fit) {
        if (motors[0].readOnTime()) fit.read(readAt, turns() * 60, 0);
        fit.sent(time, testedVolts());
    }

    void useModel(double newS, double newV, double newA, double newDelay) {
        kS = newS;
        kV = newV;
        kA = newA;
        delay = newDelay;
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
        t.put("delay", delay);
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
    public double load() {
        return motors.length * Math.max(0, power * MotorDriver.push(power, battery, kV * rpm));
    }

    @Override
    public String status() {
        return Math.round(rpm) + " of " + Math.round(target) + " rpm" + (ready() ? ", ready" : "");
    }
}
