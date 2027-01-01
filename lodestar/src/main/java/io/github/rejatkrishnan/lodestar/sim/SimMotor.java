package io.github.rejatkrishnan.lodestar.sim;

import io.github.rejatkrishnan.lodestar.hardware.MotorIO;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * A simulated motor with an encoder, for mechanisms. The drive motors are part of {@link MecanumSim}.
 *
 * <p>It sits on a REV hub, which lets go of a motor between its pulses. So less power than the turning motor makes by
 * itself does not slow it down: it coasts.
 *
 * <p>It also stands for the motor in a continuous servo, see {@link #isServo}.
 */
public final class SimMotor implements MotorIO, SimHub.Device {
    private static final double STEP = 0.0005;

    /** Seconds from one signal for a servo to the next one. */
    private static final double FRAME = 0.02;

    /** Encoder speed at full power, ticks per second. Most FTC motors are close to 2800. */
    public double freeSpeed = 2800;

    /**
     * The same for the encoder that sits on the motor itself, if another one is plugged into its port, such as one on the shaft of an arm. The
     * robot's configuration only knows the motor.
     */
    public double ownFreeSpeed = Double.NaN;

    /** Seconds to get most of the way to a new speed. Heavy flywheels are slow and rollers are quick. */
    public double timeConstant = 0.06;

    /** The mechanism cannot move past these. */
    public double lowestTicks = -Double.MAX_VALUE, highestTicks = Double.MAX_VALUE;

    /** So many ticks its ends give way when it pushes against them with all of its force. Real ones do, and so do the gears on the way there. */
    public double gives;

    /** Pull toward lower ticks, such as gravity on a lift, as a fraction of full power. */
    public double pull;

    /** Friction, as a fraction of full power. */
    public double friction = 0.01;

    /** Share of the motor's force that its gears, chains and bearings lose, whichever way it pushes. */
    public double gearLoss = 0.1;

    /** Amps that it draws at 12 V when something blocks it. This is a goBILDA motor. */
    public double stalledAmps = 9.2;

    /**
     * True if its hub only measures the current in the pulses that it sends, and says 0 for the breaks between them. So the less power the motor
     * has, the less it says. REV doesn't write which of both a hub does.
     */
    public boolean measuresPulses;

    /** Seconds before a new power takes effect. */
    public double delay = 0.012;

    /** True when the motor faces the way that makes positive power lower the ticks. */
    public boolean mountedBackward;

    /** True while its encoder's cable is off. The hub then stays at the last number, and counts on from there once the cable is back. */
    public boolean encoderOff;

    /** True while its power cable is off. Then it neither pushes nor brakes. */
    public boolean powerOff;

    /** True when its encoder counts down while the motor turns up. */
    public boolean countsBackward;

    /**
     * True for a continuous servo. It hears of a new power 50 times a second. The battery makes no difference to it, because its hub makes 5 volts out
     * of any other.
     */
    public final boolean isServo;

    /** For a servo: from this power on it turns as fast as it can, and with less than {@code nothing} it doesn't turn. */
    public double fullAt = 0.67, nothing = 0.004;

    /** For a servo: whether it coasts like a motor on a hub. Otherwise its own electronics brake it down to the speed that fits its power. */
    public boolean coasts = true;

    private double ticksPerDegree, degreesAtZero;
    private SimMotor first = this; // on this shaft; its encoder is the one that counts
    private final List<SimMotor> helpers = new ArrayList<>(); // the other motors on this shaft
    private double asked, power, time, readAt, position, speed;
    private double counted, countedAt; // by the hub, and where the shaft was then
    private final double[] sentPower = new double[64], sentAt = new double[64]; // on their way to the motor
    private int oldest, newest;
    private final double[] past = new double[100]; // positions over the last 50 ms
    private int pastSteps;
    private boolean reversed, brakes = true, off; // off means that its hub does not drive it at all
    private double draws, amps;

    /** @param now the simulator's time */
    SimMotor(double now) {
        this(now, false);
    }

    SimMotor(double now, boolean isServo) {
        time = readAt = now;
        this.isServo = isServo;
        if (isServo) delay = 0.003;
    }

    /** Turns the same shaft as another motor, whose encoder is the one that counts. */
    public void joinShaft(SimMotor other, boolean backward) {
        first = other;
        if (!other.helpers.contains(this)) other.helpers.add(this);
        mountedBackward = backward;
    }

    /** Makes the pull strongest when the arm is level and zero when it is straight up. */
    public void turnsLikeAnArm(double newTicksPerDegree, double degreesNow) {
        ticksPerDegree = newTicksPerDegree;
        degreesAtZero = degreesNow;
    }

    /** Puts the mechanism somewhere, as a hand would. */
    public void moveTo(double ticks) {
        position = Math.max(lowestTicks, Math.min(highestTicks, ticks));
        speed = 0;
        Arrays.fill(past, position);
    }

    /** Where the mechanism really is. */
    public double truePosition() {
        return position;
    }

    /** Where its shaft is, and where that was 50 ms ago. */
    double shaft() {
        return first.position;
    }

    double shaftBefore() {
        return first.past[first.pastSteps % past.length];
    }

    /** How fast it really turns, in ticks per second. */
    public double trueSpeed() {
        return speed;
    }

    @Override
    public void setPower(double newPower) {
        off = false;
        double p = Double.isNaN(newPower) ? 0 : Math.max(-1, Math.min(1, newPower)) * sign();
        if (p == asked) return;
        asked = p;
        sentPower[newest % 64] = p;
        sentAt[newest++ % 64] = isServo ? FRAME * Math.ceil(time / FRAME) : time;
    }

    private int sign() {
        return reversed != mountedBackward ? -1 : 1;
    }

    @Override
    public void setReversed(boolean isReversed) {
        reversed = isReversed;
    }

    @Override
    public void setBrake(boolean brake) {
        brakes = brake;
    }

    @Override
    public double ticks() {
        readAt = time;
        double now = Math.rint(shaft());
        if (!encoderOff) counted += countsBackward ? countedAt - now : now - countedAt;
        countedAt = now;
        return counted * sign();
    }

    /** What the hub has counted, whichever way the code calls up. */
    double rawTicks() {
        return countsDown() ? -ticks() : ticks();
    }

    double rawTicksPerSecond() {
        return countsDown() ? -ticksPerSecond() : ticksPerSecond();
    }

    @Override
    public boolean countsDown() {
        return reversed;
    }

    @Override
    public void give(double value) {
        setPower(value);
    }

    @Override
    public void letGo() {
        off = true;
        asked = Double.NaN;
        power = 0;
        oldest = newest;
    }

    @Override
    public double readAt() {
        return readAt;
    }

    /** The hub counts the ticks of the last 50 ms. So its speed comes in steps of 20, and a little late. */
    @Override
    public double ticksPerSecond() {
        if (encoderOff) return 0;
        double lately = Math.rint(shaft()) - Math.rint(shaftBefore());
        return lately * 20 * (countsBackward ? -sign() : sign());
    }

    @Override
    public double topTicksPerSecond() {
        return 0.85 * (Double.isNaN(ownFreeSpeed) ? freeSpeed : ownFreeSpeed);
    }

    @Override
    public double amps() {
        return amps;
    }

    /** What it draws from the battery, together with the others on its shaft, as a share of what a stalled motor draws at 12 V. */
    double draws() {
        return draws;
    }

    void advance(double dt, double volts) {
        if (first != this) return; // the first motor moves the shaft for all of them
        draws = 0;
        int steps = (int) Math.max(1, Math.round(dt / STEP)); // the same rounding as the clock in MecanumSim
        for (int i = 0; i < steps; i++) {
            past[pastSteps++ % past.length] = position;
            double push = push(volts, speed / freeSpeed);
            for (SimMotor each : helpers) push += each.push(volts, speed / freeSpeed);
            push /= 1 + helpers.size();
            double gravity = ticksPerDegree == 0 ? pull
                    : pull * Math.cos(Math.toRadians(degreesAtZero + position / ticksPerDegree));
            double rubs = friction + gearLoss * Math.abs(push);
            push -= gravity;
            if (gives > 0) push -= (position - Math.max(lowestTicks, Math.min(highestTicks, position))) / gives;
            if (Math.abs(speed) < freeSpeed * 0.002 && Math.abs(push) < rubs) {
                speed = 0;
            } else {
                push -= rubs * Math.signum(speed != 0 ? speed : push);
                speed += push * freeSpeed / timeConstant * STEP;
            }
            position += speed * STEP;
            if (gives > 0) continue;
            if (position < lowestTicks) {
                position = lowestTicks;
                speed = Math.max(0, speed);
            }
            if (position > highestTicks) {
                position = highestTicks;
                speed = Math.min(0, speed);
            }
        }
        draws /= steps;
    }

    /** One step in time. Returns how hard this motor pushes, as a fraction of the most it can do. */
    private double push(double volts, double back) {
        time += STEP;
        while (oldest < newest && time - sentAt[oldest % 64] >= delay) power = sentPower[oldest++ % 64];
        double given = isServo ? Math.signum(power) * Math.max(0, Math.min(1, (Math.abs(power) - nothing) / (fullAt - nothing))) : power * volts / 12;
        boolean letsGo = powerOff || off || (given == 0 ? !brakes && !isServo : coasts && given * back > 0 && Math.abs(given) < Math.abs(back));
        double pushes = letsGo ? 0 : given - back;
        amps = isServo ? Double.NaN : stalledAmps * Math.abs(measuresPulses ? pushes * power : pushes);
        if (!isServo) first.draws += Math.max(0, power * pushes);
        return pushes;
    }

    /** Slows the wheel suddenly, as launching a game piece does. */
    public void disturb(double fractionLost) {
        speed *= 1 - fractionLost;
    }
}
