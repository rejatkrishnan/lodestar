package io.github.rejatkrishnan.lodestar.mechanism;

import io.github.rejatkrishnan.lodestar.Words;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Newest;
import io.github.rejatkrishnan.lodestar.control.MotorDriver;
import io.github.rejatkrishnan.lodestar.dashboard.Panel;
import io.github.rejatkrishnan.lodestar.dashboard.View;
import io.github.rejatkrishnan.lodestar.hardware.DeviceSearch;
import io.github.rejatkrishnan.lodestar.hardware.Devices;
import io.github.rejatkrishnan.lodestar.hardware.MotorIO;
import io.github.rejatkrishnan.lodestar.sim.SimMotor;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;
import java.util.function.DoubleSupplier;

/**
 * A launcher wheel held at an exact speed.
 *
 * <p>It uses the battery voltage and a motor model, so the same RPM gives the same shot on a full
 * battery and on a tired one. After each shot it pushes at full power until the speed is back.
 *
 * <p>It works right away. While it speeds up for the first time, it finds out how heavy the wheel is and how fast its motor can turn it, with
 * any gearbox, belt or encoder. Run "Lodestar 5: Tune Mechanisms" to measure that before a match, and its friction too.
 *
 * <pre>{@code
 * public final Flywheel launcher = add(new Flywheel("launcher")
 *         .shot(30, 2600)      // from 30 inches away, 2600 RPM
 *         .shot(60, 3400));
 * ...
 * robot.launcher.spinUp(2600)                          // finishes when up to speed
 * robot.launcher.trackDistance(() -> distanceToHive)   // keeps the right speed as you drive
 * }</pre>
 *
 * <p>You don't know yet how fast it has to be? Leave out the shots. Then it begins with half of its top speed, and a driver makes it faster or
 * slower until the balls go in, see {@link #correct}.
 */
public final class Flywheel extends Mechanism {
    /** Any power the other way brakes it as hard as the hub can. */
    private static final double BRAKES = 0.02;

    /** How quickly it makes up for small errors, which may be none at all: by e times in so many parts of a second. */
    private static final double CALM = 14;

    /** Seconds that it has to stay close to its target before it is ready. */
    private static final double SETTLES = 0.03;

    /** Seconds between two readings of the encoder: soon after something has slowed it down or while it brakes, and otherwise. */
    private static final double OFTEN = 0.01, SELDOM = 0.02;

    /** It is calm once it was never further off than this share of its target for so many seconds. A ball takes several times as much. */
    private static final double CLOSE = 0.02, CALMS = 1;

    /** The smallest change of its power that is worth telling its hub. */
    private static final double SMALLEST = 0.005;

    /** While it is calm, its hub hears of a new power only every so many seconds, unless its speed would be off by this share until then. */
    private static final double WAITS = 0.05, SHOWS = 0.003;

    /** Seconds without a single tick after which nobody can say that it turns, and after which it stands for sure if its motor doesn't push. */
    private static final double STANDS = 0.1, SURELY = 0.5;

    /** When something else than its motor sets it in motion, its speed may be off by this share of it. */
    private static final double PUSHED = 0.3;

    /** A speed that is counted over a tenth of a second or less is off by about so many ticks per second. */
    private static final double SMALL = 40;

    /** So many ticks, and so much of a turn, are no accident any more. */
    private static final double TICKS = 8, TURN = 0.25;

    /** Amps that a motor draws at 12 V when something blocks it. All motors for launchers are close to that. */
    private static final double STALLED = 9;

    /** With this share of its top speed, it doesn't launch anything. */
    private static final double HARDLY = 0.05;

    /** Volts more than a wheel makes by itself. They bring any wheel forward, or draw at least 2 amps. */
    private static final double HARD = 3;

    /** Top speed of the motors for launchers, and the ticks that their own encoders count in one turn. */
    private static final double USUAL = 6000, OWN = 28;

    /** With so many ticks in a turn, its own encoder would sit behind a gearbox that is too slow for any launcher. So it is another one. */
    private static final double FINE = 1000;

    /** How far off the top speed usually is if somebody has written it down or the ticks say it, and if nobody knows it. As logarithms. */
    private static final double KNOWN = 0.15, UNKNOWN = 0.7;

    /** Without any shot in the code, it launches with this share of its top speed. */
    private static final double GUESS = 0.5;

    /** After so many seconds against something that blocks it, only this many volts lean on it. More would burn the motor. Braking ends then, too. */
    private static final double GIVES_UP = 3, LEANS = 3;

    private final String[] names;
    private boolean reversed;
    private boolean[] opposed;
    private double maxRpm = USUAL, ticksPerTurn = OWN;
    private double maxInCode = USUAL; // before anybody has measured it
    private boolean maxWritten;
    private boolean another; // it surely has another encoder than the motor's own, because it has to turn faster than that would allow
    private double tolerance = 60;
    private final TreeMap<Double, Double> shots = new TreeMap<>();
    private double anyShot = Double.NaN; // how fast it launches from everywhere if there are no shots, or NaN if nobody has said that yet
    private double distance = Double.NaN; // that it has tracked last
    private double most = Double.MAX_VALUE; // the fastest speed that a shot may have

    private Devices devices;
    private MotorIO[] motors = new MotorIO[0];
    private double target, lastTarget, rpm;
    private double power, battery = 12, steadySince;
    private double time, loopTime = 0.01; // now, and how long a loop takes on average
    private int loops;

    private boolean modelled;
    private final MotorModel motor = new MotorModel(); // in RPM, so its place is counted in turns times 60
    private final WheelObserver wheel = new WheelObserver(motor);
    private double lastTicks, readAt;
    private double countedTicks, countedAt; // when the encoder has counted last
    private double restTicks; // where it stood still last
    private boolean hasTurned; // since then
    private double fastAt; // when a reading showed last that it turns with a tenth of its top speed or more
    private boolean hasDrawn; // current, since its encoder has fallen silent
    private double pushedSince; // in vain
    private boolean silent, wasSilent; // the encoder does not count, although the wheel turns
    private boolean noPower, hadNoPower; // the motor's own cable is off, or those of all its motors
    private PowerCheck powerCheck; // whether only one of them has no power
    private double nothingAt; // when the motor drew nothing, although it was pushed
    private double askedAt; // when it asked for the current last, to see whether the motor has power
    private double hardSince, hasBeen; // since when it is pushed hard, and how fast it has been since then
    private int again; // readings in a row in which it did count after that
    private double turnedAround; // what the code or the tuning says about the ticks in a turn, if the encoder counts the other way
    private boolean away; // its hub does not answer
    private int restarts; // of its hub, which was without power each time
    private boolean ready, slowing;
    private boolean stops; // somebody wants it to stand still soon, and not only to coast
    private double closeSince = -1; // when it came close enough to its target
    private boolean rests; // it stood still, and its motor has not pushed since then
    private double offAt; // when it was further from its target last than it is while it is calm
    private double toldAt; // when its motors got another power last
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

    /**
     * Top speed of the wheel at 12 V, if you know it. Without it, Lodestar finds that out while the wheel speeds up for the first time. It
     * begins with 6000, a goBILDA or REV motor with no gearbox, or with what {@link #ticksPerTurn} says about a gearbox.
     */
    public Flywheel maxRpm(double value) {
        maxRpm = maxInCode = value;
        maxWritten = true;
        return this;
    }

    /** Encoder ticks in one turn of the wheel, negative if it counts down. The default is 28, right on a motor with no gearbox. */
    public Flywheel ticksPerTurn(double value) {
        ticksPerTurn = value;
        if (!maxWritten) maxRpm = maxInCode = isMotorsOwn() ? USUAL * OWN / Math.abs(ticksPerTurn) : USUAL;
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

    /** Records that a shot from {@code inches} away needs {@code atRpm}. Speeds in between are blended. See {@link #correct}, too. */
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
        motor.kS = t.get("kS");
        motor.kV = t.get("kV");
        motor.kA = t.get("kA");
        motor.delay = t.containsKey("delay") ? t.get("delay") : 0.012; // older files don't have it
        modelled = true;
    }

    @Override
    protected Map<String, Double> tune(TuningConsole console) {
        return new FlywheelTuner(this, console).run();
    }

    /** Gets to speed as for a match, and stops again. If it has several motors, each of them turns it alone first. */
    @Override
    protected String check(TuningConsole console) {
        return new FlywheelCheck(this, console).run();
    }

    @Override
    protected void connect(Devices from) {
        devices = from;
        motors = DeviceSearch.all(names, from::motor).toArray(new MotorIO[0]);
        for (int i = 0; i < names.length; i++) {
            motors[i].setReversed(reversed != opposed[i]);
            motors[i].setBrake(false);
        }
        powerCheck = new PowerCheck(motors, names);
        if (!modelled) guess();
        most = maxRpm; // it may be faster than anybody knows yet
        for (Double atRpm : shots.values()) most = Math.max(most, 1.2 * atRpm);
        target = power = rpm = 0;
        distance = Double.NaN;
        ready = slowing = stops = false;
        closeSince = -1;
        time = from.clock().seconds();
        startsCounting();
    }

    /** What is usual for a launcher with this top speed. */
    private void guess() {
        motor.kS = 0.3;
        motor.kV = 11.7 / maxRpm;
        motor.kA = 0.4 * motor.kV;
        motor.delay = 0.015;
    }

    /** Whether the encoder is the motor's own, as far as anybody can tell. Then its ticks say how fast the wheel turns at most. */
    private boolean isMotorsOwn() {
        return !another && Math.abs(ticksPerTurn) < FINE;
    }

    private void startsCounting() {
        countsFromHere();
        rests = true;
        wheel.begin(readAt, turns() * 60, modelled ? 0 : maxWritten || isMotorsOwn() ? KNOWN : UNKNOWN);
        if (motors[0].ticksPerSecond() != 0) comesBack(); // it turns already
    }

    private void countsFromHere() {
        lastTicks = countedTicks = restTicks = motors[0].ticks();
        readAt = pushedSince = motors[0].readAt();
        away = !motors[0].answers();
        restarts = motors[0].restarts();
        countedAt = -1e9;
        hadNoPower |= noPower;
        hasTurned = silent = noPower = hasDrawn = false;
        nothingAt = fastAt = -1e9;
    }

    /** Its hub does not answer. As soon as anything gets there again, it should turn as fast as before. */
    private void isAway() {
        away = true;
        ready = slowing = false;
        closeSince = -1;
        send(target <= 0 ? 0 : (motor.kS + motor.kV * target) / battery);
    }

    /** Its hub answers again. It says how fast the wheel is, though not very exactly. And if it has just got its power back, it does not know yet. */
    private void comesBack() {
        boolean isNew = restarts != motors[0].restarts();
        countsFromHere();
        double speed = Math.max(0, motors[0].ticksPerSecond() / ticksPerTurn * 60);
        wheel.goesOn(readAt, turns() * 60, speed, isNew ? 6 / motor.kV : 0.1 * speed + SMALL * oneTick(), oneTick());
        rests = speed == 0;
        if (speed > 0) countedAt = readAt;
    }

    /** Sets the speed and finishes at once. The wheel keeps spinning. */
    public Command spin(double atRpm) {
        return aimsFor("spin", atRpm);
    }

    private Command aimsFor(String label, double atRpm) {
        return new Command() {
            @Override
            protected void start() {
                set(atRpm);
            }

            @Override
            protected boolean isDone() {
                return true;
            }

            @Override
            protected boolean isStillDone() {
                return isSetTo(atRpm);
            }
        }.needs(this).named(name() + " " + label).doing(atRpm);
    }

    /**
     * Sets the speed and finishes when the wheel has reached it. The wheel keeps spinning.
     *
     * <p>If it does not get any closer for 2 seconds, because something blocks it or the battery is too weak, the command ends anyway, so
     * that an autonomous goes on.
     */
    public Command spinUp(double atRpm) {
        return new Command() {
            private double closest, closerAt;

            @Override
            protected void start() {
                set(atRpm);
                closest = Double.MAX_VALUE;
                closerAt = time;
            }

            @Override
            protected void run() {
                if (noPower) return;
                double off = Math.abs(target - rpm);
                if (off > closest + 5 * tolerance) closest = off; // something has slowed it down, so it begins again
                if (off > closest - tolerance) return;
                closest = off;
                closerAt = time;
            }

            @Override
            protected boolean isDone() {
                return ready() || time - closerAt > 2 || elapsed() > 10;
            }

            @Override
            protected String failure() {
                return ready() ? null : "gave up";
            }

            @Override
            protected boolean isStillDone() {
                return isSetTo(atRpm);
            }
        }.needs(this).named(name() + " spin up").doing(atRpm);
    }

    /** Keeps the wheel at the right speed for a changing distance, using the {@link #shot} table. */
    public Command trackDistance(DoubleSupplier inches) {
        Newest<DoubleSupplier> newest = new Newest<>(inches);
        return new Command() {
            @Override
            protected void run() {
                double now = newest.get().getAsDouble();
                if (!isNumber(now, "distance")) return;
                distance = now;
                target = rpmFor(now);
            }
        }.needs(this).named(name() + " track distance").doing(newest);
    }

    /** Switches the wheel off and lets it coast. */
    public Command off() {
        return aimsFor("off", 0);
    }

    /**
     * Stops the wheel about as quickly as it has started, and finishes once it hardly turns any more. With {@link #off} it still turns for a while.
     *
     * <p>If the same roller collects balls and pushes them into this wheel, that has to stand still before the robot collects.
     */
    public Command brake() {
        return new Command() {
            @Override
            protected void start() {
                set(0);
                stops = true;
            }

            @Override
            protected boolean isDone() {
                return rpm < HARDLY * maxRpm || elapsed() > GIVES_UP;
            }

            @Override
            protected boolean isStillDone() {
                return target == 0 && stops;
            }
        }.needs(this).named(name() + " brake").doing();
    }

    /** The speed from the {@link #shot} table for a distance. */
    public double rpmFor(double inches) {
        if (shots.isEmpty()) return fromAnywhere();
        Map.Entry<Double, Double> below = shots.floorEntry(inches), above = shots.ceilingEntry(inches);
        if (below == null) return above.getValue();
        if (above == null) return below.getValue();
        double span = above.getKey() - below.getKey();
        if (span < 1e-9) return below.getValue();
        return below.getValue() + (above.getValue() - below.getValue()) * (inches - below.getKey()) / span;
    }

    /** The nearest distance in the {@link #shot} table, or NaN if there is none. */
    public double nearestShot() {
        return shots.isEmpty() ? Double.NaN : shots.firstKey();
    }

    /** How fast it launches while there are no shots in the table. */
    private double fromAnywhere() {
        return Double.isNaN(anyShot) ? guessed() : anyShot;
    }

    private double guessed() {
        return Math.rint(GUESS * maxInCode / 50) * 50;
    }

    /** True if nobody has said yet how fast it has to be: not in the code, not on the dashboard, and not with {@link #correct}. */
    public boolean isGuessing() {
        return shots.isEmpty() && fromAnywhere() == guessed();
    }

    /**
     * The last shots fell short, or flew too far, so from now on it turns so much faster for shots from there. The speeds for other distances
     * change along, the less the further away they are. {@code robot.saveNumbers(robot.launcher)} keeps that for good.
     *
     * <pre>{@code when(() -> gamepad2.dpad_up).onPress(() -> robot.launcher.correct(50));}</pre>
     *
     * @param byRpm negative if it should turn slower
     */
    public void correct(double byRpm) {
        if (!isNumber(byRpm, "correction")) return;
        if (shots.isEmpty()) {
            anyShot = withinLimits(fromAnywhere() + byRpm);
            return;
        }
        double inches = Double.isNaN(distance) ? shots.firstKey() : distance;
        Double below = shots.floorKey(inches), above = shots.ceilingKey(inches);
        if (below == null) below = above;
        if (above == null) above = below;
        // Its speed is blended from these two, so both of them change, until it is right in between.
        double far = above - below < 1e-9 ? 0 : (inches - below) / (above - below), near = 1 - far, both = near * near + far * far;
        shots.put(below, withinLimits(shots.get(below) + byRpm * near / both));
        if (far > 0) shots.put(above, withinLimits(shots.get(above) + byRpm * far / both));
    }

    private double withinLimits(double atRpm) {
        return Math.max(0, Math.min(most, atRpm));
    }

    /** Sets the speed directly, without a command. */
    public void set(double atRpm) {
        if (!isNumber(atRpm, "speed")) return;
        target = atRpm;
        stops = false;
    }

    private boolean isSetTo(double atRpm) {
        return target == atRpm || !isNumber(atRpm, "speed");
    }

    /** True when the wheel has been at its target speed for a moment. */
    public boolean ready() {
        return ready && Math.abs(target - lastTarget) <= tolerance; // somebody may have asked for another speed just now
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
        loopTime = Math.max(0.002, loopTime + Math.max(0.05, 1.0 / ++loops) * (Math.min(now - time, 0.1) - loopTime));
        time = now;
        if (tuningNow) { // nothing is known about it yet
            read();
            rpm = motors[0].ticksPerSecond() / ticksPerTurn * 60;
            send(testVolts / battery);
            return;
        }
        if (Math.abs(target - lastTarget) > tolerance) pushedSince = offAt = time; // another try
        lastTarget = target;
        if (!motors[0].answers()) {
            isAway();
            return;
        }
        if (away || restarts != motors[0].restarts()) comesBack();
        if (target > maxRpm && !modelled && !maxWritten && isMotorsOwn()) {
            another = true;
            maxRpm = USUAL;
            guess();
            startsCounting();
        }
        if (noPower) {
            waitForPower();
            return;
        }
        measure();
        watchPower();
        powerCheck.see(Math.max(0, power * battery - motor.kV * motor.speed), motor.delay, time);
        judge();
        if (target <= 0) {
            slowing = stops && rpm > tolerance;
            send(slowing ? -against() : 0);
            return;
        }
        stops = false;
        double soon = wheel.speedAt(time + motor.delay), wrong = target - soon;
        double settling = motor.kA / motor.kV, stays = Math.exp(-loopTime / settling); // the share of its speed after a loop without power
        // Brake only on the way down to a lower speed, and not if one loop of that takes away too much. Otherwise friction is enough.
        double bite = (soon + motor.kS / motor.kV) * (1 - stays);
        slowing = -wrong > Math.max(slowing ? tolerance / 3 : tolerance, 0.7 * bite);
        if (slowing) {
            send(-BRAKES);
            return;
        }
        double quick = motor.kV * stays / (1 - stays), calm = calm(stays); // volts for each RPM: so many bring it to its target within one loop
        double doubt = 2 * wheel.doubt(), all = wrong * wrong + doubt * doubt;
        double sure = all > 0 && all < Double.MAX_VALUE ? wrong * wrong / all : 1;
        double volts = motor.kS + wheel.load + motor.kV * target + (calm + (quick - calm) * sure) * wrong;
        if (isBlocked()) volts = Math.min(volts, LEANS);
        double wants = Math.max(1e-3, volts / battery), change = Math.abs(wants - power);
        send(change < SMALLEST || change * battery < waits(settling) ? power : wants);
    }

    /**
     * An Expansion Hub needs over 3 ms to pass a new power on, or to read the encoder. While the wheel is calm, that would be most of what a loop
     * does, for changes that its speed hardly shows. So they wait a little, and rather for a loop that doesn't read the encoder.
     *
     * @param settling seconds that the wheel needs for two thirds of any change of its speed
     * @return a change of its volts may wait if it is smaller than that
     */
    private double waits(double settling) {
        boolean reads = readAt >= time; // in this loop
        if (!isCalm() || time - toldAt >= (reads ? 2 : 1) * WAITS) return 0;
        return SHOWS * target * motor.kV / (1 - Math.exp(-WAITS / settling));
    }

    private boolean isCalm() {
        return time - offAt > CALMS;
    }

    /**
     * The power that stops the wheel soon. The motor of a heavy one pushes the other way for that, but never draws more current than when the wheel
     * starts. The slower the wheel is, the less it pushes, so that it doesn't end up turning backward.
     */
    private double against() {
        if (silent) return BRAKES;
        double soon = Math.max(0, wheel.speedAt(time + motor.delay)), stays = Math.exp(-loopTime * motor.kV / motor.kA);
        return Math.max(BRAKES, Math.min(calm(stays) * soon, battery - motor.kV * soon) / battery);
    }

    /** So many volts for each RPM bring it to its target without a hurry. Without any, this share of its speed stays after a loop. */
    private double calm(double stays) {
        return motor.kV * (stays - Math.exp(-CALM * loopTime)) / (1 - stays);
    }

    /** A wheel that gets slower and slower while its motor pushes hard? Then the motor's cable may have come off. */
    private void watchPower() {
        boolean counts = !silent && readAt - countedAt < STANDS;
        if (power * battery - motor.kV * motor.speed < HARD) hardSince = time;
        if (!counts || time - hardSince < motor.delay + 0.05 || motor.speed > hasBeen) hasBeen = motor.speed; // until that shows for sure
        if (hasBeen - motor.speed <= 0.1 * Math.abs(hasBeen) || time - askedAt < 0.05) return;
        askedAt = time;
        if (PowerCheck.amps(motors) < 0.2) drewNothing();
    }

    /** When it says that twice in a row, it is sure that the motor gets no power. */
    private void drewNothing() {
        noPower = time - nothingAt < 0.2;
        nothingAt = time;
    }

    /** The motor does nothing. All that can be done is to look now and then whether that is still so. */
    private void waitForPower() {
        read();
        rpm = motors[0].ticksPerSecond() / ticksPerTurn * 60;
        ready = false;
        if (power > 0.3 && time - askedAt > 0.25) {
            askedAt = time;
            if (PowerCheck.amps(motors) > 0.2) startsCounting();
        }
        send(target <= 0 ? 0 : (motor.kS + motor.kV * target) / battery);
    }

    /** Works out whether it is ready, and sticks to that as long as nothing really changes. */
    private void judge() {
        rpm = silent || readAt - countedAt < STANDS ? wheel.speedAt(time) : 0;
        double off = Math.abs(target - rpm);
        if (off > CLOSE * target) offAt = time;
        boolean settled = time - wheel.changed > 0.05 || wheel.doubt() < tolerance / 2;
        if (target <= 0 || !settled || off > tolerance + (ready ? Math.min(tolerance, 2 * wheel.doubt()) : 0)) {
            ready = false;
            closeSince = -1;
        } else if (!ready) {
            if (closeSince < 0) closeSince = time;
            ready = time - closeSince >= SETTLES;
        }
    }

    private boolean read() {
        double ticks = motors[0].ticks();
        if (!motors[0].answers() || !motors[0].readOnTime()) return false; // a millisecond is more than a tick, so rather ask again in the next loop
        lastTicks = ticks;
        readAt = motors[0].readAt();
        return true;
    }

    /** Reading an encoder can take a quarter of a loop, and the model is good enough for a few loops: for so many seconds. */
    private double often() {
        if (target <= 0) return rpm < 60 ? STANDS : stops ? OFTEN : SELDOM;
        return Math.abs(target - rpm) < 0.1 * target && !isCalm() ? OFTEN : SELDOM;
    }

    private void measure() {
        double before = lastTicks, then = readAt;
        if (time - readAt < often() || !read()) return;
        double from = motor.position;
        wheel.follow(readAt);
        // No game piece takes more than half of the speed at once. If the encoder says so, its cable came off on the way, or the wheel jams.
        double expected = Math.abs(motor.position - from) / oneTick(), came = Math.abs(lastTicks - before);
        boolean few = came < 0.6 * expected && expected - came > enough() && wheel.doubt() < 0.1 * motor.speed;
        again = silent && came > 1.5 ? again + 1 : 0;
        if (motor.kV * came * oneTick() / (readAt - then) > 0.1 * battery) fastAt = readAt;
        if (few && again < 10 || Math.abs(lastTicks - countedTicks) < 1.5) { // a loose cable can bring a single tick now and then
            if (!silent) missesTicks(came > 1.5);
            return;
        }
        double moved = (lastTicks - restTicks) * Math.signum(ticksPerTurn);
        if (moved > enough()) hasTurned = true;
        if (!hasTurned && moved < 0) {
            if (moved > -enough()) return;
            if (power <= 0) { // by hand
                stands();
                return;
            }
            // It stood still, and the motor pushes up. An encoder that counts down now does so the whole time.
            turnedAround = turnedAround == 0 ? ticksPerTurn : 0;
            ticksPerTurn = -ticksPerTurn;
            silent = true; // until now
        }
        if (rests) isPushed(Math.max(readAt - then, Math.min(readAt - countedAt, STANDS)));
        else if (silent) wheel.isAt(readAt, turns() * 60, oneTick());
        else wheel.read(readAt, turns() * 60, oneTick());
        silent = hasDrawn = false;
        countedTicks = lastTicks;
        countedAt = pushedSince = readAt;
    }

    /**
     * It stood still, and now it turns although its motor does nothing. Somebody has pushed it, or the robot has turned quickly. That says nothing
     * about the wheel: if it did, the wheel would seem to get faster all by itself from then on.
     *
     * @param seconds since the last reading that is left to compare with
     */
    private void isPushed(double seconds) {
        double speed = Math.max(0, (lastTicks - countedTicks) * Math.signum(ticksPerTurn) * oneTick() / seconds);
        wheel.goesOn(readAt, turns() * 60, speed, PUSHED * speed + SMALL * oneTick(), oneTick());
    }

    /** Ticks that show for sure that it turns. */
    private double enough() {
        return Math.max(TICKS, TURN * Math.abs(ticksPerTurn));
    }

    /**
     * Too few ticks since the last reading, or none. Either the wheel stands still, or its encoder has come off, or its motor has no power.
     *
     * @param counts whether there were some
     */
    private void missesTicks(boolean counts) {
        double missing = Math.abs(motor.position - turns() * 60) / oneTick();
        double given = power * battery, back = motor.kV * motor.speed;
        if (given < 2) { // that may be too little to turn it, but a fast wheel does not stop at once either
            pushedSince = readAt;
            double since = readAt - countedAt;
            if (since > SURELY || since > STANDS && (missing < 1.5 || missing > enough() && back < 1)) stands();
            return;
        }
        if (given - back > HARD && time - hardSince > motor.delay + 0.015 && missing > TICKS && !hasDrawn && !isBlocked()) {
            double amps = PowerCheck.amps(motors); // whether it turns or not, now it draws a lot
            hasDrawn = amps > 0.5 * STALLED / 12 * (given - back);
            if (amps < 0.2) drewNothing();
            return;
        }
        if (missing < enough()) return; // too soon to tell
        if (isBlocked()) {
            stands();
        } else if (back > 0.7 * given && time - steadySince > motor.delay + 0.02) {
            // A motor that turns makes volts by itself, so it draws little. If something blocks it, it draws a lot.
            double turns = STALLED / 12 * (given - Math.min(back, given - 0.3)), blocked = STALLED / 12 * given;
            double amps = PowerCheck.amps(motors);
            // A wheel that turns a lot faster than anybody knows may draw nothing as well.
            boolean slow = counts || !hasTurned || countedAt - fastAt > 0.2;
            if (slow && !hasDrawn && amps < Math.min(0.3, 0.5 * turns)) {
                drewNothing();
                if (!noPower) return; // to be sure, it asks once more
            }
            if (noPower || amps > Math.sqrt(turns * blocked)) stands();
            else silent = wasSilent = true;
        }
    }

    private void stands() {
        rests = true;
        restTicks = countedTicks = lastTicks;
        hasTurned = false;
        wheel.standsAt(readAt, turns() * 60);
    }

    /** True when something has blocked it for 3 seconds. From then on it only leans on it, until it turns again or gets a new target. */
    public boolean isBlocked() {
        return !silent && readAt - pushedSince > GIVES_UP;
    }

    @Override
    public String problem() {
        if (noPower) return name() + "'s motor gets no power. Check its cable.";
        if (silent) {
            return name() + "'s encoder does not count. Check its cable. Until then Lodestar only knows its speed from the motor's power.";
        }
        if (turnedAround != 0) {
            return String.format(Locale.US, "%s's encoder counts down when its motor pushes up, so Lodestar has turned it around. %s", name(),
                    modelled ? "Its cables are not where they were. Run \"Lodestar 5: Tune Mechanisms\" again."
                    : Words.code("Write ticksPerTurn(" + Math.round(ticksPerTurn) + ") in ", "Write " + Math.round(ticksPerTurn)
                            + " ticks into lodestar.MyRobot.launcher in ") + Words.robot() + ".");
        }
        if (wasSilent) return name() + "'s encoder did not count for a moment. Check its cable.";
        if (hadNoPower) return name() + "'s motor got no power for a moment. Check its cable.";
        String weak = powerCheck == null ? null : powerCheck.problem(name());
        return weak != null ? weak : super.problem();
    }

    private void send(double newPower) {
        double before = power;
        power = Double.isNaN(newPower) ? 0 : Math.max(-1, Math.min(1, newPower));
        if (Math.abs(power - before) > 0.1) steadySince = time;
        if (power != before) toldAt = time;
        if (power > 0) rests = false;
        wheel.sent(time, power * battery);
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
        startsCounting();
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
        rpm = 0;
        startsCounting();
    }

    /** One tick of the encoder, in the unit that {@link #record} uses. */
    double oneTick() {
        return 60 / Math.abs(ticksPerTurn);
    }

    /** Turns of the wheel's shaft so far. */
    double turns() {
        return lastTicks / ticksPerTurn;
    }

    /** Writes down what the last loop read and then sent, so that speeds come out in RPM. */
    void record(MotorFit fit) {
        if (motors[0].readOnTime()) fit.read(readAt, turns() * 60, 0, 0);
        fit.sent(time, testedVolts());
    }

    void useModel(MotorFit fit) {
        motor.kS = fit.kS;
        motor.kV = fit.kV;
        motor.kA = fit.kA;
        motor.delay = fit.delay;
        maxRpm = (12 - motor.kS) / motor.kV;
        modelled = true;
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
        t.put("kS", motor.kS);
        t.put("kV", motor.kV);
        t.put("kA", motor.kA);
        t.put("delay", motor.delay);
        return t;
    }

    // ---- For the check --------------------------------------------------------------------------------------

    /** What was wrong the last time may be fixed now. */
    void forgetProblems() {
        if (turnedAround != 0) ticksPerTurn = turnedAround;
        turnedAround = 0;
        noPower = wasSilent = hadNoPower = false;
        powerCheck = new PowerCheck(motors, names);
    }

    /** Whatever has ended the check, the wheel stops. */
    void endCheck() {
        if (tuningNow) endTuning();
        set(0);
        stops = true;
    }

    /** The highest speed that it launches with. */
    double fastest() {
        return shots.isEmpty() ? fromAnywhere() : Collections.max(shots.values());
    }

    boolean isTuned() {
        return modelled;
    }

    /** Volts that its motors get now. */
    double volts() {
        return power * battery;
    }

    /** Volts that keep it at a speed, going by what the tuning has found. */
    double voltsFor(double atRpm) {
        return motor.kS + motor.kV * atRpm;
    }

    /** How long it takes from one speed to a higher one, going by what the tuning has found, with the battery as it is now. */
    double secondsFor(double from, double to) {
        double all = battery - motor.kS, left = all - motor.kV * to;
        return left <= 0 ? Double.POSITIVE_INFINITY : motor.kA / motor.kV * Math.log(Math.max(1, (all - motor.kV * from) / left));
    }

    double amps(int motor) {
        return motors[motor].amps();
    }

    // ---- For the simulator --------------------------------------------------------------------------------

    /** Names of its motors in the robot configuration. */
    public String[] motorNames() {
        return names.clone();
    }

    /** Sets up simulated motors that suit it. Once it is tuned, they get to speed as quickly as the real ones. */
    public void match(SimMotor[] sim) {
        SimMotor first = sim[0];
        first.mountedBackward = reversed;
        first.countsBackward = ticksPerTurn < 0;
        for (int i = 1; i < sim.length; i++) sim[i].joinShaft(first, reversed != (opposed[i] != powerFlipped[i]));
        first.freeSpeed = maxRpm * Math.abs(ticksPerTurn) / 60;
        first.timeConstant = 0.45;
        first.friction = 0.03;
        if (modelled) motor.match(sim, Math.abs(ticksPerTurn) / 60);
    }

    @Override
    protected void stop() {
        target = 0;
        send(0);
    }

    @Override
    protected void panel(Panel panel) {
        panel.slider("Speed", 0, most, () -> target, this::set);
        if (shots.isEmpty()) {
            panel.number("RPM", "For all shots, as long as the code has none", 0, most, this::fromAnywhere, v -> anyShot = v);
        }
        for (Double inches : shots.keySet()) {
            panel.number("RPM from " + Math.round(inches * 10) / 10.0 + " in", 0, most,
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
        return motors.length * Math.max(0, power * MotorDriver.push(power, battery, motor.kV * rpm));
    }

    @Override
    public String status() {
        return Math.round(rpm) + " of " + Math.round(target) + " rpm" + (ready() ? ", ready" : "");
    }
}
