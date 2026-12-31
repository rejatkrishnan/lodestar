package io.github.rejatkrishnan.lodestar.control;

/**
 * The battery's voltage at this very moment. It drops by volts as soon as motors push, but reading it takes time, so it is
 * read only a few times a second. This works out what it is in between, and learns how far this battery drops.
 *
 * <p>The load is given in volts: the sum over all motors of the power times the volts that push the motor.
 */
public final class BatteryModel {
    /** So often it needs a reading, in seconds. */
    public static final double EVERY = 0.2;

    /** How far the voltage drops for each volt of load, with a usual battery and its wires, and how much robots differ in that. */
    private static final double SAG = 0.07, DIFFERS = 0.025;

    /** Where Auto Tune has measured it, another battery or a colder day still changes it by about this share. */
    private static final double CHANGES = 0.3;

    /** No battery drops less than this, or more. */
    private static final double LEAST = 0.01, MOST = 0.25;

    /** How far the voltage wanders in a second when something else pulls on the battery, in volts, and how far the drop does. */
    private static final double WANDERS = 0.5, AGES = 0.001;

    /** How far off a reading is, in volts, and how much more for each volt of load. */
    private static final double NOISE = 0.12, PUSHED = 0.01;

    /**
     * So many ohms in the battery make a drop of one volt for each volt of load. A usual drive motor has 1.3 ohms inside, but the load often
     * changes while the battery is read, and then the drop looks smaller than it is.
     */
    private static final double OHMS = 1.55;

    /**
     * How exactly the drop has to be known to say what the battery has inside: to so much, or to this share of it. To find that out, it begins
     * with a drop that may be anything, because an old battery drops twice as far as the one that Auto Tune has measured.
     */
    private static final double SURE = 0.012, SHARE = 0.15, ANYTHING = 0.1;

    private double open = Double.NaN, sag;
    private double openVar, bothVar, sagVar; // how sure it is of the two, and how much one depends on the other
    private double others;
    private double lastReading = Double.NaN, lastTime;
    private final BatteryModel unbiased; // begins without expecting anything. Null in that one itself

    public BatteryModel() {
        this(0);
    }

    /** @param measured what {@link #sag} was when Auto Tune ran, or 0 if that is not known */
    public BatteryModel(double measured) {
        sag = measured > 0 ? measured : SAG;
        double unsure = measured > 0 ? CHANGES * measured : DIFFERS;
        sagVar = unsure * unsure;
        unbiased = new BatteryModel(ANYTHING, ANYTHING);
    }

    private BatteryModel(double sag, double unsure) {
        this.sag = sag;
        sagVar = unsure * unsure;
        unbiased = null;
    }

    /** What pulls on it besides the wheels, such as a flywheel that speeds up. */
    public void others(double load) {
        others = load;
        if (unbiased != null) unbiased.others = load;
    }

    /** Takes in the newest reading, which may be the same as last time, and how hard the wheels pulled on the battery then. */
    public void read(double time, double volts, double load) {
        if (unbiased != null) unbiased.read(time, volts, load);
        double passed = Double.isNaN(open) ? 0 : Math.max(0, time - lastTime);
        lastTime = time;
        openVar += WANDERS * WANDERS * passed;
        sagVar += AGES * AGES * passed;
        if (volts == lastReading) return;
        lastReading = volts;
        load += others;
        double noise = NOISE + PUSHED * load;
        if (Double.isNaN(open)) {
            open = volts + sag * load;
            openVar = noise * noise + load * load * sagVar;
            bothVar = load * sagVar;
            return;
        }
        // A Kalman filter for the two numbers in volts = open - sag * load.
        double a = openVar - load * bothVar, b = bothVar - load * sagVar, all = a - load * b + noise * noise;
        double missed = volts - (open - sag * load);
        open += a / all * missed;
        sag = Math.max(LEAST, Math.min(MOST, sag + b / all * missed));
        openVar -= a * a / all;
        bothVar -= a * b / all;
        sagVar -= b * b / all;
    }

    /** The voltage while the wheels pull this hard. */
    public double under(double load) {
        return Math.max(7, Math.min(14.5, open - sag * (load + others)));
    }

    /** The voltage with nothing running. */
    public double open() {
        return open;
    }

    /** How far the voltage drops for each volt of load. */
    public double sag() {
        return sag;
    }

    /**
     * How many ohms the battery has inside, together with its wires and plugs. About 0.1 is good, and an old battery has twice as many. 0 until
     * the robot has driven enough to tell.
     */
    public double ohms() {
        double sure = Math.max(SURE, SHARE * unbiased.sag);
        return unbiased.sagVar > sure * sure ? 0 : OHMS * unbiased.sag;
    }
}
