package io.github.rejatkrishnan.lodestar.control;

import java.util.Arrays;

/** What the four drive motors were told lately, and when that reaches their wheels. The first command has the number 0. */
final class Commands {
    private static final int KEPT = 128;
    private static final double[] NONE = new double[4];

    private final double[] times = new double[KEPT];
    private final double[] volts = new double[KEPT];
    private final double[][] powers = new double[KEPT][4];
    private int forgotten, count; // there have been so many commands since the forgotten ones

    /** From now on, it is as if there had not been any commands yet. */
    void forget() {
        forgotten += count;
        count = 0;
    }

    /** Remembers the forgotten ones again. */
    void recall() {
        count += forgotten;
        forgotten = 0;
    }

    private int slot(int command) {
        return (forgotten + command) % KEPT;
    }

    /** Records motor powers sent at {@code time}. */
    void add(double time, double[] wheelPowers, double batteryVolts) {
        int slot = slot(count);
        times[slot] = time;
        volts[slot] = batteryVolts;
        System.arraycopy(wheelPowers, 0, powers[slot], 0, 4);
        count++;
    }

    /** True if these are the powers that the motors got last. */
    boolean isLast(double[] wheelPowers) {
        return forgotten + count > 0 && Arrays.equals(powers[slot(count + KEPT - 1)], wheelPowers);
    }

    /** A motor was off since then, whatever it was told. NaN stands for that. */
    void wasOff(int motor, double since) {
        int first = count;
        while (first > 0 && first > count - KEPT + 1 && times[slot(first - 1)] > since) first--;
        // From that moment on, there is one more command.
        for (int i = count; i > first; i--) copy(i - 1, i);
        copy(first - 1, first);
        times[slot(first)] = since;
        count++;
        for (int i = first; i < count; i++) powers[slot(i)][motor] = Double.NaN;
    }

    private void copy(int from, int to) {
        times[slot(to)] = from < 0 ? 0 : times[slot(from)];
        volts[slot(to)] = volts(from);
        System.arraycopy(powers(from), 0, powers[slot(to)], 0, 4);
    }

    /** How many there have been. */
    int count() {
        return count;
    }

    /**
     * The newest command that has reached the wheels by {@code time}, or -1.
     *
     * @param latency how many seconds a command takes to reach them
     */
    int active(double time, double latency) {
        for (int i = count - 1; i >= 0 && i > count - KEPT; i--) if (arrives(i, latency) <= time) return i;
        return -1;
    }

    /** The command that was in force so many seconds before this one was given, or the oldest one that is still known. */
    int before(int command, double seconds) {
        int first = command;
        while (first > 0 && first > count - KEPT + 1 && times[slot(command)] - times[slot(first)] < seconds) first--;
        return first;
    }

    /** When a command reaches the wheels. */
    double arrives(int command, double latency) {
        return times[slot(command)] + latency;
    }

    /** The powers of a command, all zero for -1. NaN stands for a motor that is off. */
    double[] powers(int command) {
        return command < 0 ? NONE : powers[slot(command)];
    }

    /** The battery's voltage at that time. */
    double volts(int command) {
        return command < 0 ? 12 : volts[slot(command)];
    }
}
