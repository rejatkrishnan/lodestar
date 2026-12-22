package io.github.rejatkrishnan.lodestar.control;

/** A source of time in seconds. The robot uses the system clock and the simulator uses its own. */
public interface Clock {
    double seconds();

    Clock SYSTEM = () -> System.nanoTime() * 1e-9;
}
