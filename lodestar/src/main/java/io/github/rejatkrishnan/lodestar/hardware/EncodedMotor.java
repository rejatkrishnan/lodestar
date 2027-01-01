package io.github.rejatkrishnan.lodestar.hardware;

/** A motor or a servo, together with an encoder that does not sit on it, but on something that it turns. */
public final class EncodedMotor implements MotorIO {
    private final MotorIO motor;
    private final EncoderIO encoder;
    private boolean reversed;

    public EncodedMotor(MotorIO motor, EncoderIO encoder) {
        this.motor = motor;
        this.encoder = encoder;
    }

    @Override
    public void setPower(double power) {
        motor.setPower(power);
    }

    @Override
    public void setReversed(boolean isReversed) {
        reversed = isReversed;
        motor.setReversed(isReversed);
    }

    @Override
    public void setBrake(boolean brake) {
        motor.setBrake(brake);
    }

    @Override
    public double amps() {
        return motor.amps();
    }

    /** Nobody knows how many gears are between the motor and this encoder. */
    @Override
    public double topTicksPerSecond() {
        return Double.NaN;
    }

    @Override
    public double ticks() {
        return reversed ? -encoder.ticks() : encoder.ticks();
    }

    @Override
    public double hubTicks() {
        return reversed ? -encoder.hubTicks() : encoder.hubTicks();
    }

    @Override
    public double readAt() {
        return encoder.readAt();
    }

    @Override
    public boolean readOnTime() {
        return encoder.readOnTime();
    }

    @Override
    public boolean answers() {
        return encoder.answers();
    }

    @Override
    public int restarts() {
        return encoder.restarts();
    }

    @Override
    public double lostAt() {
        return encoder.lostAt();
    }

    @Override
    public int jumps() {
        return encoder.jumps();
    }

    @Override
    public double ticksPerSecond() {
        return reversed ? -encoder.ticksPerSecond() : encoder.ticksPerSecond();
    }

    @Override
    public double turn() {
        return encoder.turn();
    }
}
