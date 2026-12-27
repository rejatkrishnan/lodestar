package io.github.rejatkrishnan.lodestar.hardware;

/** The encoder of a wheel on the floor, at a port of a REV hub, whichever way a motor there turns. */
public final class HubEncoder implements Encoder {
    private final Hub hub;
    private final int port;
    private final double ticks; // for each inch, or 1

    public HubEncoder(Hub hub, int port, double ticks) {
        this.hub = hub;
        this.port = port;
        this.ticks = ticks;
        hub.hasWheel(port, ticks);
    }

    @Override
    public double getAsDouble() {
        return hub.read() ? hub.count(port) / ticks : Double.NaN;
    }

    @Override
    public int restarts() {
        return hub.restarts();
    }

    @Override
    public void readAgain() {
        hub.readAgain();
    }
}
