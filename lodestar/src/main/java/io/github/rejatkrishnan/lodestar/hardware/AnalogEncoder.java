package io.github.rejatkrishnan.lodestar.hardware;

import java.util.function.DoubleSupplier;

/**
 * An encoder at an analog port, such as the fourth wire of some servos. Its voltage grows evenly with its angle, and begins anew after a whole
 * turn. So it always knows its angle, also right after the robot was switched on.
 *
 * <p>Where the voltage begins anew, a hub may catch it somewhere on its way down. So a reading only counts if it is about where the encoder has to be by
 * now, or if the next ones say the same.
 */
public final class AnalogEncoder implements EncoderIO {
    /** Ticks of a whole turn. An analog port hardly tells smaller angles apart. */
    public static final double TURN = 1024;

    /** It may be so many turns away from where its last speed would have brought it, and more after a longer time: turns for each square second. */
    private static final double OFF = 0.012, SPEEDS_UP = 150;

    /** An odd reading counts after so many in a row that go on evenly from it, no faster than so many turns per second. */
    private static final int SURE = 5;
    private static final double FASTEST = 12;

    /** It has jumped if it is so many turns further away than its speeds before and after that explain, and does not come back. */
    private static final double JUMPS = 0.035;

    /** After so many seconds without a reading it may be anywhere. Until then, the next reading has to agree if it seems to have jumped. */
    private static final double ANYWHERE = 0.06;

    /** The voltage always trembles by about this much, in ticks. Without this, a mechanism that stands still would be corrected all the time. */
    private static final double STAYS = 1;

    /** Its speed is the one of the last so many seconds, or of all the readings that it remembers. And its last speed is the one of so many. */
    private static final double LATELY = 0.05, LAST = 0.008;
    private static final int REMEMBERS = 16;

    private final Hub hub;
    private final DoubleSupplier volts;
    private final double most;
    private double ticks = Double.NaN, readAt, lookedAt = Double.NaN; // of the last reading that counts, and of the last one of all
    private double odd, oddSpeed; // the last one that did not count, and how fast they go on
    private int odds; // so many in a row
    private double jump, after; // how far away the first one of these was, and after how many seconds
    private int jumps;
    private final double[] places = new double[REMEMBERS], times = new double[REMEMBERS];
    private int newest = -1; // of these, counted from the first one of all

    /**
     * @param volts by the last reading of its hub
     * @param most the volts of a whole turn
     */
    public AnalogEncoder(Hub hub, DoubleSupplier volts, double most) {
        this.hub = hub;
        this.volts = volts;
        this.most = most;
        readAt = hub.readAt();
    }

    private void look() {
        if (!hub.read() || lookedAt == hub.readAt()) return;
        double now = volts.getAsDouble() / most * TURN, before = lookedAt;
        lookedAt = hub.readAt();
        if (Double.isNaN(ticks)) {
            ticks = now;
        } else {
            double seconds = lookedAt - readAt, last = lookedAt - before, from = odds > 1 ? odd + oddSpeed * last : odd;
            double its = speed(LAST) * seconds, way = closest(now - ticks), off = way - its;
            boolean goesOn = odds == 1 ? Math.abs(closest(now - odd)) < FASTEST * last * TURN : odds > 1 && fits(now - from, last);
            boolean counts = odds > 0 && goesOn || seconds > ANYWHERE || Math.abs(closest(off)) < JUMPS * TURN;
            if (!goesOn && odds < 3) { // more than that in a row have said it already
                jump = Math.max(0, Math.max(way - Math.max(0, its), Math.min(0, its) - way)); // none if it has only slowed down
                after = seconds;
            }
            odds = counts && fits(off, seconds) ? 0 : goesOn ? odds + 1 : 1;
            oddSpeed = closest(now - odd) / last;
            odd = now;
            if (odds > 0 && odds < SURE) return;
            odds = 0;
            if (Math.min(jump - 1.5 * Math.abs(oddSpeed) * after, Math.abs(closest(off))) > JUMPS * TURN) {
                jumps++;
                newest = -1; // that was no speed
            }
            if (Math.abs(way) > STAYS) ticks += way;
        }
        readAt = lookedAt;
        newest++;
        places[newest % REMEMBERS] = ticks;
        times[newest % REMEMBERS] = readAt;
    }

    /** Whether it can be so far from where it was expected, after so many seconds. */
    private static boolean fits(double off, double seconds) {
        return Math.abs(closest(off)) < (OFF + SPEEDS_UP * seconds * seconds) * TURN;
    }

    /** The same way without whole turns. */
    private static double closest(double way) {
        return way - TURN * Math.rint(way / TURN);
    }

    private double speed(double lately) {
        int first = newest;
        while (first > 0 && first > newest - REMEMBERS + 1 && readAt - times[first % REMEMBERS] < lately) first--;
        double seconds = newest < 0 ? 0 : readAt - times[first % REMEMBERS];
        return seconds > 0 ? (ticks - places[first % REMEMBERS]) / seconds : 0;
    }

    @Override
    public double ticks() {
        synchronized (hub) {
            look();
            return Double.isNaN(ticks) ? 0 : ticks;
        }
    }

    @Override
    public double readAt() {
        return readAt;
    }

    /** Also false when the last reading was odd. Then {@link #ticks} are still those of the one before. */
    @Override
    public boolean readOnTime() {
        return odds == 0 && hub.onTime();
    }

    @Override
    public boolean answers() {
        return !hub.isSilent();
    }

    @Override
    public double ticksPerSecond() {
        synchronized (hub) {
            look();
            return speed(LATELY);
        }
    }

    @Override
    public int jumps() {
        return jumps;
    }

    @Override
    public double turn() {
        return TURN;
    }
}
