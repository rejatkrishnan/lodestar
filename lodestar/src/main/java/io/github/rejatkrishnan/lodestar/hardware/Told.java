package io.github.rejatkrishnan.lodestar.hardware;

/**
 * What a motor or a servo should do. Telling a hub something takes over a millisecond, so it only hears what is new. And it hears it again
 * when it may have forgotten it.
 */
class Told {
    final Hub hub;
    final Hub.Output output;

    /** When it was told something last, or NaN if nobody has a say in what it does now. */
    double at = Double.NaN;

    /** True if it was seen to be on since then. */
    boolean seenOn;

    /** True once the hub has answered that it got something for it. From then on it is on, unless the hub loses its power. */
    boolean isOn;

    private final double smallestChange;
    private double wanted = Double.NaN, sent = Double.NaN;
    private boolean minus;

    Told(Hub hub, Hub.Output output, double smallestChange) {
        this.hub = hub;
        this.output = output;
        this.smallestChange = smallestChange;
        hub.add(this);
    }

    /** From now on it should get this power, or go to this position. */
    final void tell(double value) {
        synchronized (hub) {
            double last = wanted;
            wanted = value;
            boolean stops = value == 0 && sent != 0, full = Math.abs(value) == 1 && sent != value;
            if (value == sent || !stops && !full && Math.abs(value - sent) < smallestChange) return;
            // It hears that as soon as the hub answers again. Only a zero goes out anyway, because the program may end before that.
            if (hub.isSilent() && (value != 0 || last == 0)) return;
            send(value);
        }
    }

    private void send(double value) {
        at = hub.seconds();
        seenOn = false;
        output.tell(value);
        boolean heard = hub.heard(at);
        isOn |= heard;
        sent = heard ? value : Double.NaN; // it may get there even if no answer comes back
    }

    /**
     * If it is off, tells it to stay off. That goes the same way as any new power, although nothing comes of it: the FTC SDK sends nothing
     * twice, but it takes minus zero for something new.
     */
    final void stayOff() {
        synchronized (hub) {
            if (wanted != 0 || sent != 0 || hub.isSilent()) return;
            minus ^= true;
            send(minus ? -0.0 : 0.0);
        }
    }

    /** Switches it off until the code wants something new from it. */
    final void letGo() {
        synchronized (hub) {
            leave();
            forget();
            isOn = false;
            if (hub.isSilent()) return;
            double now = hub.seconds();
            output.letGo();
            hub.heard(now);
        }
    }

    /** What it was told may be gone. */
    void forget() {
        sent = Double.NaN;
    }

    /** Somebody else has switched it off, so it stays off until the code wants something new from it. */
    void leave() {
        at = wanted = Double.NaN;
    }

    /** Tells it once more what it should do. */
    void tellAgain() {
        if (!Double.isNaN(wanted)) tell(wanted);
    }
}
