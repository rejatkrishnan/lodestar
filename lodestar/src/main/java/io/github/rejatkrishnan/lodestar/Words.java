package io.github.rejatkrishnan.lodestar;

import java.util.Collection;

/**
 * How messages call the place where a team describes its robot. Mostly that is Robot.java. For a robot that is described with blocks, it is
 * the Blocks program that did so. Teams don't need this class.
 */
public final class Words {
    private static volatile String blocks;

    private Words() {}

    /** From now on, messages are for a robot that is described in the Blocks program of this name, or in Robot.java if this is null. */
    public static void robotIsIn(String blocksProgram) {
        blocks = blocksProgram;
    }

    /** Where the robot is described, such as "Robot.java". */
    public static String robot() {
        String its = blocks;
        return its == null ? "Robot.java" : "your program \"" + its + "\"";
    }

    /** The same for a text in which code has a look of its own. */
    public static String robotAsCode() {
        return blocks == null ? "`Robot.java`" : robot();
    }

    /** What to write there: some Java, or a block. */
    public static String code(String java, String block) {
        return blocks == null ? java : block;
    }

    /** Several things in one sentence: "a, b and c" if {@code last} is " and ". */
    public static String list(Collection<String> things, String last) {
        StringBuilder all = new StringBuilder();
        int i = 0;
        for (String each : things) {
            if (i > 0) all.append(i == things.size() - 1 ? last : ", ");
            all.append(each);
            i++;
        }
        return all.toString();
    }
}
