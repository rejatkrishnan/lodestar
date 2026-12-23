package io.github.rejatkrishnan.lodestar.dashboard;

import io.github.rejatkrishnan.lodestar.geometry.Pose;

/** Places that {@link SomePaths} uses from another file. */
class Spots {
    static final Pose CORNER = Pose.of(-58, 57.5, 90);
    static final double LANE = 38;

    double lane() {
        return LANE + 1;
    }
}
