package com.pedropathing.utils;

import java.util.concurrent.TimeUnit;

/**
 * Takes the place of Pedro Pathing's Timer, with the same methods, but runs on simulated time. Without it
 * Pedro Pathing's end-of-path timeout would never expire here, which would be unfair to it.
 */
public class Timer {
    private long started;

    public Timer() {
        reset();
    }

    public void reset() {
        started = SimTime.nanoTime();
    }

    public long nanoseconds() {
        return SimTime.nanoTime() - started;
    }

    public double get(TimeUnit unit) {
        return unit.convert(nanoseconds(), TimeUnit.NANOSECONDS);
    }

    public double milliseconds() {
        return get(TimeUnit.MILLISECONDS);
    }

    public double seconds() {
        return nanoseconds() * 1e-9;
    }
}
