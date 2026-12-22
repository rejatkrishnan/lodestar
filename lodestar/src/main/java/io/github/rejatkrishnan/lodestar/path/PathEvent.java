package io.github.rejatkrishnan.lodestar.path;

import io.github.rejatkrishnan.lodestar.command.Command;

/** Something to start when the robot reaches a point on a path. */
public final class PathEvent {
    /** Inches from the start of the path. */
    public final double distance;

    public final Command command;

    PathEvent(double distance, Command command) {
        this.distance = distance;
        this.command = command;
    }
}
