package io.github.rejatkrishnan.lodestar.hardware;

import java.util.function.BooleanSupplier;

/** The encoder at a motor port of a REV hub. After the hub was without power for a moment, it counts on from where it was. */
public final class PortEncoder implements EncoderIO {
    private final Hub hub;
    private final int port;
    private final BooleanSupplier countsDown;
    private double counted, before; // by the encoder, and that much of it before the hub was without power
    private double readAt;
    private int restarts;

    /** An encoder that is plugged into a port of its own, or into the one of a motor that has nothing to do with it. */
    public PortEncoder(Hub hub, int port) {
        this(hub, port, () -> false);
    }

    /** @param countsDown whether it counts down where the code calls up */
    PortEncoder(Hub hub, int port, BooleanSupplier countsDown) {
        this.hub = hub;
        this.port = port;
        this.countsDown = countsDown;
        hub.uses(port);
        restarts = hub.restarts();
        readAt = hub.readAt();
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
            return countsDown.getAsBoolean() ? -counted : counted;
        }
    }

    @Override
    public double hubTicks() {
        synchronized (hub) {
            double all = ticks();
            return countsDown.getAsBoolean() ? all + before : all - before;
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
            return countsDown.getAsBoolean() ? -hub.speed(port) : hub.speed(port);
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
}
