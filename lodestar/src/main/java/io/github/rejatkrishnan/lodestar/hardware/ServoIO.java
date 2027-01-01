package io.github.rejatkrishnan.lodestar.hardware;

/** A servo that moves to a position from 0 to 1. */
public interface ServoIO {
    void setPosition(double position);

    /** Sends it nothing any more until it gets a new position. Most servos are limp then, so that a hand can turn them. */
    default void letGo() {}
}
