package io.github.rejatkrishnan.lodestar.sim;

import io.github.rejatkrishnan.lodestar.hardware.MotorIO;
import java.util.Arrays;

/** A simulated motor with an encoder, for mechanisms. The drive motors are part of {@link MecanumSim}. */
public final class SimMotor implements MotorIO {
    private static final double STEP = 0.0005;

    /** Encoder speed at full power, ticks per second. Most FTC motors are close to 2800. */
    public double freeSpeed = 2800;

    /** Seconds to get most of the way to a new speed. Heavy flywheels are slow and rollers are quick. */
    public double timeConstant = 0.06;

    /** The mechanism cannot move past these. */
    public double lowestTicks = -Double.MAX_VALUE, highestTicks = Double.MAX_VALUE;

    /** Pull toward lower ticks, such as gravity on a lift, as a fraction of full power. */
    public double pull;

    /** Friction, as a fraction of full power. */
    public double friction = 0.01;

    /** Seconds before a new power takes effect. */
    public double delay = 0.012;

    /** True when the motor faces the way that makes positive power lower the ticks. */
    public boolean mountedBackward;

    private double ticksPerDegree, degreesAtZero;
    private SimMotor shaft; // another motor turning the same shaft, or null
    private int motorsOnShaft = 1;
    private double asked, power, time, position, speed, others;
    private final double[] sentPower = new double[64], sentAt = new double[64]; // on their way to the motor
    private int oldest, newest;
    private final double[] past = new double[100]; // positions over the last 50 ms
    private int pastSteps;
    private boolean reversed;

    /** Turns the same shaft as another motor, whose encoder is the one that counts. */
    public void joinShaft(SimMotor other, boolean backward) {
        shaft = other;
        other.motorsOnShaft++;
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

    @Override
    public void setPower(double newPower) {
        double p = Math.max(-1, Math.min(1, newPower)) * sign();
        if (p == asked) return;
        asked = p;
        sentPower[newest % 64] = p;
        sentAt[newest++ % 64] = time;
    }

    private int sign() {
        return reversed != mountedBackward ? -1 : 1;
    }

    @Override
    public void setReversed(boolean isReversed) {
        reversed = isReversed;
    }

    @Override
    public void setBrake(boolean brake) {}

    @Override
    public double ticks() {
        return Math.rint(shaft == null ? position : shaft.position) * sign();
    }

    /** The hub counts the ticks of the last 50 ms. So its speed comes in steps of 20, and a little late. */
    @Override
    public double ticksPerSecond() {
        SimMotor m = shaft == null ? this : shaft;
        return (Math.rint(m.position) - Math.rint(m.past[m.pastSteps % past.length])) * 20 * sign();
    }

    void advance(double dt, double volts) {
        int steps = (int) Math.max(1, Math.round(dt / STEP)); // the same rounding as the clock in MecanumSim
        for (int i = 0; i < steps; i++) {
            time += STEP;
            past[pastSteps++ % past.length] = position;
            while (oldest < newest && time - sentAt[oldest % 64] >= delay) power = sentPower[oldest++ % 64];
            if (shaft != null) continue;
            double total = (power + others) / motorsOnShaft;
            double gravity = ticksPerDegree == 0 ? pull
                    : pull * Math.cos(Math.toRadians(degreesAtZero + position / ticksPerDegree));
            double push = total * volts / 12 - gravity;
            if (Math.abs(speed) < freeSpeed * 0.002 && Math.abs(push) < friction) {
                speed = 0;
            } else {
                push -= friction * Math.signum(speed != 0 ? speed : push);
                speed += (push * freeSpeed - speed) / timeConstant * STEP;
            }
            position += speed * STEP;
            if (position < lowestTicks) {
                position = lowestTicks;
                speed = Math.max(0, speed);
            }
            if (position > highestTicks) {
                position = highestTicks;
                speed = Math.min(0, speed);
            }
        }
        if (shaft == null) others = 0;
        else shaft.others += power;
    }

    /** Slows the wheel suddenly, as launching a game piece does. */
    public void disturb(double fractionLost) {
        speed *= 1 - fractionLost;
    }
}
