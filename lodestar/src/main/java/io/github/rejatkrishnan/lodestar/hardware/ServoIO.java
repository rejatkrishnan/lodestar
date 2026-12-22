package io.github.rejatkrishnan.lodestar.hardware;

/** A servo that moves to a position from 0 to 1. */
public interface ServoIO {
    void setPosition(double position);
}
