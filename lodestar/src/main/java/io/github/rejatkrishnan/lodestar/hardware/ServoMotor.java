package io.github.rejatkrishnan.lodestar.hardware;

/** A continuous servo that moves a mechanism as a motor would. It has no encoder that anybody could read, and nobody can tell what it draws. */
public final class ServoMotor implements MotorIO {
    private final CrServoIO servo;
    private boolean reversed, brakes = true, limp = true;

    public ServoMotor(CrServoIO servo) {
        this.servo = servo;
    }

    /**
     * Without any power, it holds still, or it is limp, see {@link #setBrake}. It gets no signal at all before its first move, because some of them creep
     * along when they are told to stand still.
     */
    @Override
    public void setPower(double power) {
        boolean letsGo = power == 0 && (limp || !brakes);
        if (letsGo && !limp) servo.letGo();
        if (!letsGo) servo.setPower(reversed ? -power : power);
        limp = letsGo;
    }

    @Override
    public void setReversed(boolean isReversed) {
        reversed = isReversed;
    }

    /** @param brake false if it should be limp when its power is zero, so that a hand can move it */
    @Override
    public void setBrake(boolean brake) {
        brakes = brake;
    }

    @Override
    public double topTicksPerSecond() {
        return Double.NaN;
    }

    @Override
    public double ticks() {
        return 0;
    }

    @Override
    public double readAt() {
        return 0;
    }

    @Override
    public double ticksPerSecond() {
        return 0;
    }
}
