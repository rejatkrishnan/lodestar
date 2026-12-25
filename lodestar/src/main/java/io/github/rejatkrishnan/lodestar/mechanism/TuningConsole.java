package io.github.rejatkrishnan.lodestar.mechanism;

import io.github.rejatkrishnan.lodestar.hardware.Hub;
import java.util.List;
import java.util.Locale;

/**
 * How a mechanism's tuning talks to the person holding the gamepad. Each call shows some lines, runs the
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

    /** Tuning cannot go on. The message says what to check on the robot. */
    public static final class Problem extends RuntimeException {
        private static final long serialVersionUID = 1;

        public Problem(String whatToCheck) {
            super(whatToCheck);
        }
    }

    /** The same console. But as soon as one of these hubs fails, tuning stops, because whatever it measures then is wrong. */
    final TuningConsole watching(List<Hub> hubs) {
        for (Hub hub : hubs) hub.isFineNow(); // whatever has happened before
        TuningConsole all = this;
        return new TuningConsole() {
            @Override
            public Keys loop(String... lines) {
                Keys pressed = all.loop(lines);
                String fault = Hub.fault(hubs);
                if (fault != null) throw new Problem(fault + " Then tune again.");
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

    /** Shows a question until A (true) or B (false) is pressed. */
    public final boolean ask(String... lines) {
        while (true) {
            Keys k = loop(lines);
            if (k.yes) return true;
            if (k.no) return false;
        }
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
