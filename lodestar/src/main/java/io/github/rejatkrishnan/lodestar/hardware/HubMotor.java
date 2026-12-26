package io.github.rejatkrishnan.lodestar.hardware;

/** A motor on a REV hub, and its encoder. After the hub was without power for a moment, the encoder counts on from where it was. */
public final class HubMotor implements MotorIO {
    private final Hub hub;
    private final int port;
    private final Hub.Motor motor;
    private final Told told;
    private Boolean brakes; // or null if nobody has said that
    private double counted, before; // by the encoder, and that much of it before the hub was without power
    private double readAt;
    private int restarts;

    public HubMotor(Hub hub, int port, Hub.Motor motor) {
        this.hub = hub;
        this.port = port;
        this.motor = motor;
        hub.uses(port);
        restarts = hub.restarts();
        readAt = hub.readAt();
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
        synchronized (hub) {
            if (hub.read()) {
                if (restarts != hub.restarts()) before = counted;
                restarts = hub.restarts();
                counted = before + hub.count(port);
                readAt = hub.readAt();
            }
            return motor.countsDown() ? -counted : counted;
        }
    }

    @Override
    public double hubTicks() {
        synchronized (hub) {
            double all = ticks();
            return motor.countsDown() ? all + before : all - before;
        }
    }

    @Override
    public double readAt() {
        return readAt;
    }

    @Override
    public boolean readOnTime() {
        return hub.onTime();
    }

    @Override
    public double ticksPerSecond() {
        synchronized (hub) {
            if (!hub.read()) return 0;
            return motor.countsDown() ? -hub.speed(port) : hub.speed(port);
        }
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
        return !hub.isSilent();
    }

    @Override
    public int restarts() {
        return hub.restarts();
    }

    @Override
    public double lostAt() {
        return hub.lostAt();
    }

    @Override
    public double topTicksPerSecond() {
        return motor.topTicksPerSecond();
    }
}
