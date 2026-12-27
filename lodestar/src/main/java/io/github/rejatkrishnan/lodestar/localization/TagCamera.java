package io.github.rejatkrishnan.lodestar.localization;

import io.github.rejatkrishnan.lodestar.plan.RobotWatcher;
import java.util.List;

/** A camera that finds AprilTags. */
public interface TagCamera {
    /** Adds every tag seen since the last call. Must return right away. */
    void collect(TagMap map, List<TagSighting> out);

    String name();

    CameraMount mount();

    void setMount(CameraMount mount);

    /** False if nobody knows its lens. Then it sees tags too near or too far, until it has been calibrated. */
    default boolean knowsLens() {
        return true;
    }

    /**
     * Looks for other robots in the same pictures, or null if this camera can't. It only finds any if it sees enough of the floor. See
     * {@link RobotWatcher#sees}.
     */
    default RobotWatcher robots() {
        return null;
    }

    /** Turns the camera off. */
    default void close() {}
}
