package org.firstinspires.ftc.teamcode.race.tuner;

import io.github.rejatkrishnan.lodestar.control.Clock;
import java.util.function.BooleanSupplier;

/** The time that Pedro Pathing's tuner goes by: the real one on a robot, and the simulator's in a simulation. */
public final class Time {
    public static Clock clock = Clock.SYSTEM;

    /** What to do while the tuner waits. A simulation lets time pass here. */
    public static Runnable pass = Thread::yield;

    /** Says when somebody has pressed STOP. */
    public static BooleanSupplier stopped = () -> false;

    private Time() {}

    public static long nanoTime() {
        return (long) (clock.seconds() * 1e9);
    }

    public static void sleep(long millis) {
        for (double end = clock.seconds() + millis / 1000.0; clock.seconds() < end && !stopped.getAsBoolean(); ) pass.run();
    }
}
