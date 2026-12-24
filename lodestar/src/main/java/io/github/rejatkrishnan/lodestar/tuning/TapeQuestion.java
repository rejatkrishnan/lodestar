package io.github.rejatkrishnan.lodestar.tuning;

import io.github.rejatkrishnan.lodestar.mechanism.TuningConsole;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * Something that only a person with a tape measure can say. {@link AutoTuner} asks this on a robot without odometry wheels, and the
 * robot stands still until there is an answer.
 */
public final class TapeQuestion {
    private final String[] text;
    private final String no; // what B means, or null
    private double inches; // the number as it is now, or NaN if there is nothing to measure
    private boolean yes, refused;

    private TapeQuestion(double inches, String no, String... text) {
        this.inches = inches;
        this.no = no;
        this.text = text;
    }

    /** @param known the robot has been measured before, and that can still be right */
    static TapeQuestion putTape(boolean ahead, boolean known) {
        return new TapeQuestion(Double.NaN, known ? "keep what was measured last time" : null,
                "MEASURE " + (ahead ? 1 : 2) + " OF 2", "",
                "Put a strip of tape on the floor, along the " + edge(ahead) + " of the robot.",
                "Then step back and press A. The robot " + (ahead ? "drives 3 feet ahead" : "slides 3 feet to its left")
                        + ", slowly.");
    }

    /** @param inches about how far the robot thinks it was */
    static TapeQuestion howFar(boolean ahead, double inches) {
        return new TapeQuestion(Math.rint(10 * inches) / 10, "it did not " + (ahead ? "drive ahead" : "slide to its left"),
                "MEASURE " + (ahead ? 1 : 2) + " OF 2", "",
                "How far is it now from the tape to the " + edge(ahead) + " of the robot?");
    }

    private static String edge(boolean ahead) {
        return ahead ? "BACK edge" : "RIGHT side";
    }

    /** What to show on the Driver Station. */
    public List<String> lines() {
        List<String> all = new ArrayList<>(Arrays.asList(text));
        all.add("");
        if (!Double.isNaN(inches)) {
            all.add(String.format(Locale.US, "    %.1f in  (%.1f cm)", inches, 2.54 * inches));
            all.add("");
            all.add("D-pad up and down: 0.1 in    right and left: 1 in");
            all.add("A: that is right");
        }
        if (no != null) all.add("B: " + no);
        return all;
    }

    /** Takes in which buttons have been pressed. */
    public void press(TuningConsole.Keys keys) {
        if (keys.yes) yes = true;
        else if (keys.no && no != null) refused = true;
        if (Double.isNaN(inches)) return;
        inches += (keys.up ? 0.1 : 0) - (keys.down ? 0.1 : 0) + (keys.right ? 1 : 0) - (keys.left ? 1 : 0);
        inches = Math.max(0, inches);
    }

    /** The simulator knows how far it was. */
    void answer(double measured) {
        inches = measured;
        yes = true;
    }

    boolean isAnswered() {
        return yes || refused;
    }

    /** True if B was pressed. */
    boolean isRefused() {
        return refused;
    }

    double inches() {
        return inches;
    }
}
