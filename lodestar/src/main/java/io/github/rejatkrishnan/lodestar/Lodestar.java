package io.github.rejatkrishnan.lodestar;

/** The library itself. */
public final class Lodestar {
    /** The number of this release. The build file reads it from here. */
    public static final String VERSION = "0.28.0";

    private Lodestar() {}

    /** For internal use: what the drivers hear when the team's code says something like NaN, which Java gives for zero divided by zero. */
    public static String notANumber(String what, double value) {
        return what + " is not a number (" + value + "), so Lodestar ignores it. Look for a division by zero in your code.";
    }
}
