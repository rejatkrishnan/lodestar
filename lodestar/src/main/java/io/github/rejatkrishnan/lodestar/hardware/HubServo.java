package io.github.rejatkrishnan.lodestar.hardware;

/** A servo on a REV hub, of either kind. */
public final class HubServo implements ServoIO, CrServoIO {
    private final Told told;

    public HubServo(Hub hub, Hub.Output servo) {
        told = new Told(hub, servo, 0);
    }

    @Override
    public void setPosition(double position) {
        told.tell(position);
    }

    @Override
    public void setPower(double power) {
        told.tell(power);
    }
}
