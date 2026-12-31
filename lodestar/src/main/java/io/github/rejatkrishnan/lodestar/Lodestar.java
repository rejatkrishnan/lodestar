package io.github.rejatkrishnan.lodestar;

/** The library itself. */
public final class Lodestar {
    /** The number of this release. The build file reads it from here. */
    public static final String VERSION = "0.37.0-camera";

    private static volatile String pushed;

    private Lodestar() {}

    /** When a laptop pushed the team's code that the robot has now, such as "2:32:10 PM". Null if that came with the app, by "Run". */
    public static String pushed() {
        return pushed;
    }

    /** For internal use. */
    public static void codeIsFrom(String push) {
        pushed = push;
    }

    /** For internal use: what the drivers hear when the team's code says something like NaN, which Java gives for zero divided by zero. */
    public static String notANumber(String what, double value) {
        return what + " is not a number (" + value + "), so Lodestar ignores it. Look for a division by zero in your code.";
    }
}
