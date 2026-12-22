package io.github.rejatkrishnan.lodestar.localization;

import java.util.List;

/** A camera that finds AprilTags. */
public interface TagCamera {
    /** Adds every tag seen since the last call. Must return right away. */
    void collect(TagMap map, List<TagSighting> out);

    String name();

    CameraMount mount();

    void setMount(CameraMount mount);

    /** Turns the camera off. */
    default void close() {}
}
