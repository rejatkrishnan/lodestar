package io.github.rejatkrishnan.lodestar.control;

/** What the four drive motors were told lately, and when that reaches their wheels. Commands are counted from the first one ever sent. */
final class Commands {
    private static final int KEPT = 128;
    private static final double[] NONE = new double[4];

    private final double[] times = new double[KEPT];
    private final double[] volts = new double[KEPT];
    private final double[][] powers = new double[KEPT][4];
    private int count;

    void forget() {
        count = 0;
    }

    /** Records motor powers sent at {@code time}. */
    void add(double time, double[] wheelPowers, double batteryVolts) {
        int slot = count % KEPT;
        times[slot] = time;
        volts[slot] = batteryVolts;
        System.arraycopy(wheelPowers, 0, powers[slot], 0, 4);
        count++;
    }

    /** How many there have been so far. */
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
        while (first > 0 && first > count - KEPT + 1 && times[command % KEPT] - times[first % KEPT] < seconds) first--;
        return first;
    }

    /** When a command reaches the wheels. */
    double arrives(int command, double latency) {
        return times[command % KEPT] + latency;
    }

    /** The powers of a command, all zero for -1. */
    double[] powers(int command) {
        return command < 0 ? NONE : powers[command % KEPT];
    }

    /** The battery's voltage at that time. */
    double volts(int command) {
        return command < 0 ? 12 : volts[command % KEPT];
    }
}
