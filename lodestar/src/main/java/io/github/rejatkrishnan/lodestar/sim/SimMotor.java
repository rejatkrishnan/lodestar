package io.github.rejatkrishnan.lodestar.sim;

import io.github.rejatkrishnan.lodestar.hardware.MotorIO;

/** A simulated motor with an encoder, for mechanisms. The drive motors are part of {@link MecanumSim}. */
public final class SimMotor implements MotorIO {
    /** Encoder speed at full power, ticks per second. Every goBILDA 5203 motor is close to 2800. */
    public double freeSpeed = 2800;

    /** Seconds to get most of the way to a new speed. Heavy flywheels are slow and rollers are quick. */
    public double timeConstant = 0.06;

    /** The mechanism cannot move past these. */
    public double lowestTicks = -Double.MAX_VALUE, highestTicks = Double.MAX_VALUE;

    /** Constant pull, as a fraction of full power, such as gravity on a lift. */
    public double pull;

    private double power, position, speed;
    private boolean reversed;

    @Override
    public void setPower(double newPower) {
        power = Math.max(-1, Math.min(1, newPower)) * (reversed ? -1 : 1);
    }

    @Override
    public void setReversed(boolean isReversed) {
        reversed = isReversed;
    }

    @Override
    public void setBrake(boolean brake) {}

    @Override
    public double ticks() {
        return Math.rint(position) * (reversed ? -1 : 1);
    }

    @Override
    public double ticksPerSecond() {
        return speed * (reversed ? -1 : 1);
    }

    void advance(double dt, double volts) {
        double direction = reversed ? -1 : 1;
        double want = (power * volts / 12 - pull * direction) * freeSpeed;
        if (power == 0 && pull != 0) want *= 0.5; // braking slows the fall
        speed += (want - speed) * (1 - Math.exp(-dt / timeConstant));
        position += speed * dt;
        double low = reversed ? -highestTicks : lowestTicks, high = reversed ? -lowestTicks : highestTicks;
        if (position < low) {
            position = low;
            speed = Math.max(0, speed);
        }
        if (position > high) {
            position = high;
            speed = Math.min(0, speed);
        }
    }

    /** Slows the wheel suddenly, as launching a game piece does. */
    public void disturb(double fractionLost) {
        speed *= 1 - fractionLost;
    }
}
