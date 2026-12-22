package com.pedropathing.utils;

import io.github.rejatkrishnan.lodestar.control.Clock;

/** The simulator's clock, for Pedro Pathing's timers. */
public final class SimTime {
    public static Clock clock = () -> System.nanoTime() * 1e-9;

    /** Lets one loop's worth of simulated time pass. */
    public static Runnable passTime = () -> {};

    private SimTime() {}

    public static long nanoTime() {
        return (long) (clock.seconds() * 1e9);
    }

    public static void sleep(long millis) {
        double until = clock.seconds() + millis / 1000.0;
        while (clock.seconds() < until) passTime.run();
    }
}
