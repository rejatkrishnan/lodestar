package io.github.rejatkrishnan.lodestar.hardware;

import java.util.function.DoubleSupplier;

/** What an encoder has counted, in ticks or in inches. NaN while its hub does not answer. */
public interface Encoder extends DoubleSupplier {
    /** How often its hub was without power. Each time after that, the encoder has counted from zero. */
    default int restarts() {
        return 0;
    }

    /** The last loop was long ago. The next reading has to be a new one. */
    default void readAgain() {}

    /** The same encoder. If nobody can say how often its hub was without power, then it never was. */
    static Encoder of(DoubleSupplier encoder) {
        return encoder == null || encoder instanceof Encoder ? (Encoder) encoder : encoder::getAsDouble;
    }

    static Encoder[] of(DoubleSupplier[] encoders) {
        if (encoders == null) return null;
        Encoder[] all = new Encoder[encoders.length];
        for (int i = 0; i < all.length; i++) all[i] = of(encoders[i]);
        return all;
    }
}
