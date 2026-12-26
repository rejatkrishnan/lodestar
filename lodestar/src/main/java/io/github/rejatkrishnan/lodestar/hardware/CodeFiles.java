package io.github.rejatkrishnan.lodestar.hardware;

import java.util.Collections;
import java.util.List;

/**
 * The files with a team's code, which the path maker reads and changes. The simulator finds them on the laptop. A robot has them itself if
 * they were written with OnBot Java.
 */
public interface CodeFiles {
    /** Every Java file, by its place, such as "autos/ClosedSideAuto.java". */
    default List<String> files() {
        return Collections.emptyList();
    }

    /**
     * The one of these files that holds nothing but paths, for a robot that is programmed with FTC Blocks. There, a block drives a path by its
     * name. Null if there is no such file.
     */
    default String drawnPaths() {
        return null;
    }

    /** What is in one of these files, or null. */
    default String read(String file) {
        return null;
    }

    /**
     * Changes one of these files, but only if it still is as it was when it was read. Returns what to tell the page if that did not
     * work, and null if it did.
     */
    default String write(String file, String before, String after) {
        return "This simulator cannot save. Copy the code instead.";
    }

    /**
     * What is wrong with the code since it was changed, such as "Robot.java, line 12: ';' expected". If somebody still has to look, this
     * takes as long as that takes.
     */
    default List<String> mistakes() {
        return Collections.emptyList();
    }
}
