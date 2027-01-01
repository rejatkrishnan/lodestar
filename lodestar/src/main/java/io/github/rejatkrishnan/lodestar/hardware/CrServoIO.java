package io.github.rejatkrishnan.lodestar.hardware;

/** A continuous rotation servo. */
public interface CrServoIO {
    void setPower(double power);

    /** Sends it nothing any more until it gets a new power. Most servos are limp then, so that a hand can turn them. */
    default void letGo() {
        setPower(0);
    }
}
