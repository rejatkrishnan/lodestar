package io.github.rejatkrishnan.lodestar.hardware;

import io.github.rejatkrishnan.lodestar.control.Clock;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * One of the robot's hubs. It is read only once in a loop, for all of its encoders together. And when it has lost its cable or its power for
 * a moment, this makes sure that everything goes on.
 *
 * <p>What a hub is told while its cable is off never gets there. And one that was without power has forgotten everything: its motors are
 * off, its servos are limp, and its encoders count from zero. So once it answers again, all of its motors and servos are told once more what
 * they should do.
 */
public final class Hub {
    /** What the FTC SDK, or the simulator, can do with a hub. */
    public interface Link {
        /** What people call it, such as "Expansion Hub 2". */
        String name();

        /** Reads all of its encoders at once. False if it did not answer. */
        boolean read();

        /** What the encoder at a port has counted since the hub got its power, by the last reading. */
        double count(int port);

        /** How fast that encoder counts, in ticks per second. */
        double speed(int port);

        /** False from the first command without an answer until the hub says something again. Asking for this takes no time. */
        boolean answers();

        /** Whatever comes next has to be sent, even if the hub has been told or asked the same a moment ago. */
        void forget();
    }

    /** Something on the hub that does as it is told: a motor or a servo. */
    public interface Output {
        /** Tells it a power, or a position. */
        void tell(double value);

        /** Asks the hub whether it is on. */
        boolean isOn();
    }

    /** A motor on the hub, with its encoder. */
    public interface Motor extends Output {
        void setReversed(boolean reversed);

        /** Whether it brakes or coasts when its power is zero. */
        void setBrake(boolean brake);

        /** True if its encoder counts down when it turns the way that the code calls up. */
        boolean countsDown();

        double amps();

        double topTicksPerSecond();
    }

    private static final int PORTS = 4;

    /** A hub that hears nothing for so many seconds switches everything off by itself. This leaves some room. */
    private static final double FAILS_SAFE = 2.2;

    /** When an answer takes so many seconds, the hub did not hear the question at first. It may have started again by then. */
    private static final double SLOW = 0.09;

    /** Seconds between two tries to reach a hub that does not answer, and after which its answer to anything that got there has come. */
    private static final double TRIES = 0.03, ANSWERS = 0.02;

    /** Seconds after which it asks again whether everything is still on, and how long the FTC SDK goes by its memory instead of asking. */
    private static final double ASKS = 1, REMEMBERS = 0.6;

    /** A Servo Hub answers, but has no encoders to read. After so many tries that is clear. */
    private static final int NO_ENCODERS = 5;

    /** The drivers hear of a hub once it has been silent for so many seconds. */
    private static final double WORTH_SAYING = 0.4;

    /** How many times more likely it is that a hub was without power than not, when something that it was told to do is off. As a logarithm. */
    private static final double WAS_OFF = 3;

    /** The same for one that has answered everything in time. And in less than so many seconds, no hub starts again. */
    private static final double ALL_WAS_WELL = -8, STARTS = 0.02;

    /** The encoder of a motor counts so many ticks in a second at most. Others count more, and that shows in their speed. */
    private static final double FASTEST = 3500;

    private final Link link;
    private final Clock clock;
    private final boolean canLoseCable;
    private final List<Told> outputs = new ArrayList<>();
    private int next; // the output to tell again in the next loop
    private int asked; // the one that was asked last

    private boolean silent, off; // it does not answer, or it has switched everything off
    private double troubleSince = Double.NaN; // since the first command that was not answered at once, or NaN when all is well
    private double heardAt, triesAt, asksAt, patience = ASKS;
    private double silentAt = Double.NEGATIVE_INFINITY; // when it was last asked something in vain
    private double quiet; // the longest time between two answers since the last reading
    private int restarts;
    private double lostAt = Double.NEGATIVE_INFINITY; // its power, the last time

    private boolean hasOdometry;
    private double oddAt = Double.NEGATIVE_INFINITY; // when it last answered late, or answered again
    private double longest; // the seconds that it did not answer
    private int silences, cuts, unclear; // how often it did not answer, how often because it had no power, and how often nobody can tell
    private boolean sensorWasOff; // since the trouble began
    private String happened; // to it since START, in words, or null

    private int unread; // answers in a row that did not say anything about encoders

    private boolean old = true, onTime = true;
    private double readAt, usual = Double.NaN; // when that was, and how long it mostly takes
    private final double[] counts = new double[PORTS], speeds = new double[PORTS];
    private final boolean[] areWheels = new boolean[PORTS];

    /** @param canLoseCable false for the hub that runs the program. If that one has no power, there is no program either */
    public Hub(Link link, boolean canLoseCable, Clock clock) {
        this.link = link;
        this.canLoseCable = canLoseCable;
        this.clock = clock;
        heardAt = readAt = clock.seconds();
        asksAt = heardAt + ASKS;
    }

    /** The robot finds out where it is with something that is plugged into this hub. */
    public void hasOdometry() {
        hasOdometry = true;
    }

    /** The encoder at this port belongs to a wheel on the floor, so there is no end where it stops. */
    void hasWheel(int port) {
        areWheels[port] = true;
    }

    void add(Told output) {
        outputs.add(output);
        next = outputs.size();
    }

    /** The next reading comes from the hub again. */
    public void beginLoop() {
        old = true;
        double now = clock.seconds();
        if (!link.answers()) silent = true; // somebody else has noticed that
        if (silent) {
            if (now < triesAt && !link.answers()) return;
            triesAt = now + TRIES;
            look();
        } else if (!Double.isNaN(troubleSince)) {
            look();
        } else if (next < outputs.size()) {
            outputs.get(next++).tellAgain(); // one in each loop, because that takes several milliseconds
        } else if (canLoseCable && now > asksAt) {
            ask(now);
        }
    }

    /** Has the hub read all of its encoders, unless that has been done in this loop. False if it does not answer. */
    public boolean read() {
        if (old && !silent) look();
        return !silent;
    }

    private void look() {
        old = false;
        double before = clock.seconds();
        boolean good = link.read();
        double now = clock.seconds(), took = now - before;
        boolean heard = heard(before);
        if (!heard) silentAt = before;
        unread = heard && !good ? unread + 1 : 0;
        if (!heard || !good && unread < NO_ENCODERS) {
            silent = true;
            return;
        }
        if (silent || off || !Double.isNaN(troubleSince) || quiet > STARTS && seemsNew(now)) comesBack(now);
        if (silent || !good) return;
        quiet = 0;
        for (int i = 0; i < PORTS; i++) {
            counts[i] = link.count(i);
            speeds[i] = link.speed(i);
        }
        if (Double.isNaN(usual)) usual = Math.min(took, SLOW);
        // The hub looks at them somewhere in the middle, or in the middle of the last try, when it did not hear the ones before.
        readAt = took > SLOW ? now - usual / 2 : before + took / 2;
        onTime = took <= 1.5 * usual;
        usual += 0.05 * (Math.min(took, 3 * usual) - usual);
    }

    /** The hub answers again, or something about it is odd. Finds out whether it was without power. */
    private void comesBack(double now) {
        link.forget();
        double told = Double.isNaN(troubleSince) ? readAt : troubleSince;
        // How many times more likely it is that it was, than that it was not. As a logarithm.
        double odds = off ? WAS_OFF : silent || !Double.isNaN(troubleSince) ? 0 : ALL_WAS_WELL;
        // Whatever was on before the trouble began is still on, unless the hub was without power. That says nothing about something that was
        // told once more meanwhile, because it may have got there after the hub had its power again. But then the hub has answered soon.
        for (int i = 0; i < outputs.size() && !off && now - heardAt < FAILS_SAFE; i++) {
            Told each = outputs.get(i);
            if (!each.isOn || !(each.at < Math.max(told, silentAt - ANSWERS))) continue;
            odds = each.output.isOn() ? -Double.MAX_VALUE : WAS_OFF;
            break;
        }
        if (!link.answers()) {
            silent = true;
            return;
        }
        for (int i = 0; i < PORTS; i++) {
            odds += hasBegunAnew(counts[i], speeds[i], link.count(i), link.speed(i), now - readAt, !areWheels[i]);
        }
        boolean started = odds > 0;
        if (started) {
            restarts++;
            lostAt = (heardAt + Math.max(heardAt, told)) / 2; // somewhere between its last answer and the first one that did not come
            for (int i = 0; i < outputs.size(); i++) outputs.get(i).isOn = false;
        }
        if (started || silent || off) {
            for (int i = 0; i < outputs.size(); i++) outputs.get(i).forget();
            next = 0;
        }
        if (started || silent || off || sensorWasOff) {
            silences++;
            if (started || sensorWasOff) cuts++;
            else if (odds > -1) unclear++;
            longest = Math.max(longest, now - heardAt);
            happened = whatHappened();
        }
        sensorWasOff = false;
        silent = off = false;
        troubleSince = Double.NaN;
        heardAt = oddAt = now;
    }

    /**
     * True if all of its encoders seem to have begun anew since the last reading, going by a quick look. A robot can also drive back to where
     * they began to count, but not in no time.
     */
    private boolean seemsNew(double now) {
        double before = 0, after = 0;
        boolean jumped = false;
        for (int i = 0; i < PORTS; i++) {
            double fastest = FASTEST + 2 * (Math.abs(speeds[i]) + Math.abs(link.speed(i)));
            jumped |= Math.abs(link.count(i) - counts[i]) > 50 + fastest * (now - readAt);
            before += Math.abs(counts[i]);
            after += Math.abs(link.count(i));
        }
        return jumped && after < 0.1 * before;
    }

    /**
     * There are two ways to explain what an encoder says now. Either its hub was without power, and has counted from zero for a moment. Or it
     * has counted on all the time. This compares how likely the two would bring about these numbers.
     *
     * @param speedBefore of the encoder then, in ticks per second
     * @param speed of the encoder now
     * @param seconds since it said {@code before}
     * @param hasEnds whether something such as a lift may have fallen back to one of its ends
     * @return the logarithm of how many times more likely the first one is
     */
    static double hasBegunAnew(double before, double speedBefore, double now, double speed, double seconds, boolean hasEnds) {
        double moved = Math.abs(now - before), counted = Math.abs(now), fast = Math.abs(speedBefore) + Math.abs(speed);
        if (counted < 3 && Math.abs(before) < 3) return 0; // nothing has moved there, or nothing is plugged in
        double little = 100 + 0.1 * Math.abs(speed), much = 3000 + seconds * Math.abs(speed);
        // Whatever moves mostly goes on about as fast as it does before and after that.
        double off = Math.abs(now - before - seconds * (speedBefore + speed) / 2), usual = 20 + 0.15 * seconds * fast;
        // Most mechanisms stand still, also without power. Some fall back to where they were at INIT, which is where the hub began to count.
        boolean rests = Math.abs(speed) < 50, back = hasEnds && rests && counted < 10;
        double anew = (rests && counted < 3 ? 0.1 : 0) + 0.15 / little * Math.exp(-counted / little);
        double on = (rests && moved < 3 ? 0.07 : 0) + (back ? 0.01 : 0) + 0.15 / much * Math.exp(-moved / much)
                + 0.15 / usual * Math.exp(-off / usual);
        return Math.log(Math.max(anew, 1e-30) / Math.max(on, 1e-30));
    }

    /**
     * Asks whether something is still on that was told to be a while ago. If not, the hub was without power and nobody has noticed, or the
     * battery was too weak for a moment, so that the hub refused.
     */
    private void ask(double now) {
        asksAt = now + patience;
        Told first = nextOn(now);
        if (first == null) return;
        boolean isOn = first.output.isOn();
        if (!heard(now)) return;
        patience = isOn ? ASKS : 2 * patience;
        first.seenOn |= isOn;
        if (isOn) return;
        Told second = nextOn(now);
        isOn = second != first && second.output.isOn();
        if (!heard(now)) return;
        if (isOn) {
            // The hub is all right, so this is about one of them.
            if (first.seenOn) first.leave(); // the team's own code has switched it off
            else first.forget();
            first.tellAgain();
            return;
        }
        off = true;
        look();
    }

    /** The next one that was told something so long ago that the FTC SDK really asks the hub about it, or null. */
    private Told nextOn(double now) {
        for (int i = 0; i < outputs.size(); i++) {
            asked = (asked + 1) % outputs.size();
            Told each = outputs.get(asked);
            if (now - each.at > REMEMBERS) return each;
        }
        return null;
    }

    /** Call this after each command, and after each reading of a sensor, with the time before it. Returns whether the hub has answered. */
    public boolean heard(double sentAt) {
        double now = clock.seconds();
        boolean answers = link.answers();
        if ((!answers || now - sentAt > SLOW) && Double.isNaN(troubleSince)) troubleSince = sentAt;
        if (Double.isNaN(troubleSince)) {
            quiet = Math.max(quiet, now - heardAt);
            heardAt = now;
        }
        if (!answers) silent = true;
        return answers;
    }

    double seconds() {
        return clock.seconds();
    }

    // ---- What people should know --------------------------------------------------------------------------

    /** What people call it, such as "Expansion Hub 2". */
    public String name() {
        return link.name();
    }

    /** What is wrong with it, or what has happened to it since START, in words for the drivers. Null when all is well. */
    public String problem() {
        if (silent && clock.seconds() - heardAt >= WORTH_SAYING) return fault() + " Until then, nothing that is plugged into it works.";
        return happened == null || !hasOdometry ? happened : happened + " The robot may be a few inches off from now on.";
    }

    /** The same without what it means for the drivers, and without waiting whether the hub answers again. */
    public String fault() {
        if (!silent) return happened;
        return link.name() + " does not answer. " + (canLoseCable ? "Check the thin cable between it and the Control Hub, and its power cable."
                : "If that goes on, switch the robot off and on again.");
    }

    /** The first fault of these hubs, or null. */
    public static String fault(List<Hub> hubs) {
        for (int i = 0; i < hubs.size(); i++) if (hubs.get(i).fault() != null) return hubs.get(i).fault();
        return null;
    }

    private String whatHappened() {
        String what, check;
        if (cuts > 0) {
            what = " had no power " + (cuts == 1 ? "for a moment" : cuts + " times");
            check = "its power cable and the battery";
        } else {
            what = String.format(Locale.US, silences == 1 ? " did not answer for %.1f seconds" : " stopped answering %2$d times, once for %1$.1f"
                    + " seconds", longest, silences);
            check = !canLoseCable ? "that nothing metal touches it" : "the thin cable between it and the Control Hub" + (unclear == silences
                    ? ", and its power cable" : "");
        }
        return link.name() + what + ". Check " + check + ".";
    }

    /** Whatever has happened to it before START is no longer worth a word, as soon as it answers again. */
    public void isFineNow() {
        if (silent) return;
        happened = null;
        silences = cuts = unclear = 0;
        longest = 0;
    }

    /**
     * A sensor that gets its power from this hub was without power. Returns whether this hub is the reason.
     *
     * @param workedAt when that sensor has worked last
     */
    public boolean tookPowerFromSensor(double workedAt) {
        if (!Double.isNaN(troubleSince)) {
            sensorWasOff = true;
        } else if (!(oddAt >= workedAt)) {
            return false;
        } else if (cuts == 0) {
            cuts = 1;
            silences = Math.max(1, silences);
            happened = whatHappened();
        }
        return true;
    }

    /**
     * True if the odometry does not work because of this hub.
     *
     * @param workedAt when the odometry has worked last
     */
    public boolean stopsOdometry(double workedAt) {
        return hasOdometry && (silent || !link.answers() || workedAt < oddAt);
    }

    /** True while the hub does not answer. */
    public boolean isSilent() {
        return silent;
    }

    /** How often it was without power since the program has begun. Its encoders have counted from zero then. */
    public int restarts() {
        return restarts;
    }

    /** About when that was the last time, or negative infinity. */
    public double lostAt() {
        return lostAt;
    }

    /** What the encoder at a port has counted, by the last reading. */
    public double count(int port) {
        return counts[port];
    }

    /** How fast it counts, in ticks per second. */
    public double speed(int port) {
        return speeds[port];
    }

    /** When the encoders were read last. */
    public double readAt() {
        return readAt;
    }

    /** False when this reading took much longer than most. Then nobody knows when in that time the hub looked. */
    public boolean onTime() {
        return onTime;
    }
}
