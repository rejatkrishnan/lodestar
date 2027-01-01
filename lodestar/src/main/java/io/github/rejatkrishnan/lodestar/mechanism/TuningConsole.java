package io.github.rejatkrishnan.lodestar.mechanism;

import io.github.rejatkrishnan.lodestar.hardware.Hub;
import java.util.List;
import java.util.Locale;

/**
 * How tuning a mechanism, or checking it, talks to the person holding the gamepad. Each call shows some lines, runs the
 * robot for one loop, and says which buttons were pressed.
 */
public abstract class TuningConsole {
    /** Buttons that were pressed since the last loop, and where the left stick is. */
    public static final class Keys {
        public boolean yes, no, up, down, left, right;

        /** Left stick, from -1 (toward you) to 1 (away from you). */
        public double stick;
    }

    /** The OpMode has ended, so tuning must stop at once. */
    public static final class Stopped extends RuntimeException {
        private static final long serialVersionUID = 1;

        public Stopped() {
            super("The OpMode was stopped");
        }
    }

    /** Something is wrong, so this cannot go on. The message says what to check on the robot. */
    public static final class Problem extends RuntimeException {
        private static final long serialVersionUID = 1;

        public Problem(String whatToCheck) {
            super(whatToCheck);
        }
    }

    /** This part is left out. Somebody wants it that way, see {@link #announce}, or it can't be done. */
    public static final class Skipped extends RuntimeException {
        private static final long serialVersionUID = 1;

        /** Somebody has pressed B. */
        public Skipped() {
            super();
        }

        /** @param why it can't be done, such as "nobody has tuned it yet" */
        public Skipped(String why) {
            super(why);
        }
    }

    /**
     * The same console. But as soon as one of these hubs fails, this ends with a {@link Problem}, because whatever it measures then is wrong.
     *
     * @param then what to do after the hub works again
     */
    final TuningConsole watching(List<Hub> hubs, String then) {
        for (Hub hub : hubs) hub.isFineNow(); // whatever has happened before
        TuningConsole all = this;
        return new TuningConsole() {
            @Override
            public Keys loop(String... lines) {
                Keys pressed = all.loop(lines);
                String fault = Hub.fault(hubs);
                if (fault != null) throw new Problem(fault + then);
                return pressed;
            }

            @Override
            public double seconds() {
                return all.seconds();
            }
        };
    }

    /** Shows these lines, runs one loop and returns what was pressed. Throws {@link Stopped} at the end. */
    public abstract Keys loop(String... lines);

    /** Seconds on the robot's clock. */
    public abstract double seconds();

    /** Shows the lines until A is pressed. */
    public final void waitForYes(String... lines) {
        while (!loop(lines).yes) { /* loop() runs the robot */ }
    }

    /** Shows the lines for so many seconds. */
    public final void show(double seconds, String... lines) {
        double until = seconds() + seconds;
        while (seconds() < until) loop(lines);
    }

    /** Says what comes next, before anything moves. A begins with it. B leaves it out, and then this throws {@link Skipped}. */
    public final void announce(String title, String... whatComes) {
        String[] lines = new String[whatComes.length + 5];
        lines[0] = title;
        lines[1] = lines[whatComes.length + 2] = "";
        System.arraycopy(whatComes, 0, lines, 2, whatComes.length);
        lines[whatComes.length + 3] = "A: go";
        lines[whatComes.length + 4] = "B: leave this out";
        if (!ask(lines)) throw new Skipped();
    }

    /** Shows a question until A (true) or B (false) is pressed. */
    public final boolean ask(String... lines) {
        while (true) {
            Keys k = loop(lines);
            if (k.yes) return true;
            if (k.no) return false;
        }
    }

    /** For an arm or a turret that can't get to a place whose angle is easy to see. */
    static final String ANYWHERE = "Then move it to any place where you can tell its angle.";
    static final String TOO_CLOSE = "Those two places are too close together. Try again with two that are further apart.";

    /** Asks for the angle of an arm or a turret, in degrees. */
    final double angle(boolean arm) {
        return number(arm ? "How many degrees above level is it now? Below level, the number is negative."
                : "How many degrees to the left does it point now? To the right, the number is negative.", 45, 1, 15);
    }

    /** Asks how far apart the two ends of a lift are. */
    final double distance(double guess) {
        double inches = number("How far apart were those two places, in inches?", guess > 0 && guess < 1000 ? guess : 20, 0.1, 1);
        if (inches <= 0) throw new Problem("The distance must be more than zero.");
        return inches;
    }

    /** Lets the person choose a number with the D-pad, and press A when it is right. */
    public final double number(String question, double start, double small, double big) {
        double value = start;
        while (true) {
            Keys k = loop(question, "", String.format(Locale.US, "    %.2f", value), "",
                    String.format(Locale.US, "D-pad up and down: %.2f    right and left: %.1f", small, big),
                    "A: that is right");
            if (k.yes) return value;
            if (k.up) value += small;
            if (k.down) value -= small;
            if (k.right) value += big;
            if (k.left) value -= big;
        }
    }
}
