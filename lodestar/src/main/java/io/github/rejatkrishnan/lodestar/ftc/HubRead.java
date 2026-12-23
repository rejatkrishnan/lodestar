package io.github.rejatkrishnan.lodestar.ftc;

import io.github.rejatkrishnan.lodestar.control.Clock;
import java.util.function.IntSupplier;

/** Knows when the encoders of one hub were read. Whoever asks first in a loop has all of them read at once. */
final class HubRead {
    private final Clock clock;
    private boolean old = true, onTime = true;
    private double at, usual;

    HubRead(Clock clock) {
        this.clock = clock;
    }

    /** The next reading comes from the hub again. */
    void beginLoop() {
        old = true;
    }

    int read(IntSupplier encoder) {
        if (!old) return encoder.getAsInt();
        double before = clock.seconds();
        int ticks = encoder.getAsInt();
        double took = clock.seconds() - before;
        at = before + took / 2; // the hub looks at them somewhere in the middle
        if (usual == 0) usual = took;
        onTime = took < 1.5 * usual;
        usual += 0.05 * (Math.min(took, 3 * usual) - usual);
        old = false;
        return ticks;
    }

    double at() {
        return at;
    }

    /** False when this reading took much longer than most. Then nobody knows when in that time the hub looked. */
    boolean onTime() {
        return onTime;
    }
}
