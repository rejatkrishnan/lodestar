package io.github.rejatkrishnan.lodestar.hardware;

/** A motor on a REV hub, and its encoder. */
public final class HubMotor implements MotorIO {
    private final Hub hub;
    private final Hub.Motor motor;
    private final PortEncoder encoder;
    private final Told told;
    private Boolean brakes; // or null if nobody has said that

    public HubMotor(Hub hub, int port, Hub.Motor motor) {
        this.hub = hub;
        this.motor = motor;
        encoder = new PortEncoder(hub, port, motor::countsDown);
        told = new Told(hub, motor, 0.005) {
            @Override
            void tellAgain() {
                if (brakes != null) setBrake(brakes);
                super.tellAgain();
            }
        };
    }

    @Override
    public void setPower(double power) {
        told.tell(Double.isNaN(power) ? 0 : Math.max(-1, Math.min(1, power)));
    }

    /** If it is off, tells it once more to be off. Without need, this only costs time. */
    public void stayOff() {
        told.stayOff();
    }

    @Override
    public void setReversed(boolean reversed) {
        synchronized (hub) {
            motor.setReversed(reversed);
            told.forget();
        }
    }

    @Override
    public void setBrake(boolean brake) {
        synchronized (hub) {
            brakes = brake;
            if (hub.isSilent()) return;
            double now = hub.seconds();
            motor.setBrake(brake);
            hub.heard(now);
        }
    }

    @Override
    public double ticks() {
        return encoder.ticks();
    }

    @Override
    public double hubTicks() {
        return encoder.hubTicks();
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
    public double ticksPerSecond() {
        return encoder.ticksPerSecond();
    }

    @Override
    public double amps() {
        synchronized (hub) {
            if (hub.isSilent()) return Double.NaN;
            double now = hub.seconds(), amps = motor.amps();
            return hub.heard(now) ? amps : Double.NaN;
        }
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
    public double topTicksPerSecond() {
        return motor.topTicksPerSecond();
    }
}
