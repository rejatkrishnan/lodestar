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

    @Override
    public boolean equals(Object other) {
        return other instanceof PathEvent && ((PathEvent) other).distance == distance && ((PathEvent) other).command.doesTheSameAs(command);
    }

    @Override
    public int hashCode() {
        return Double.valueOf(distance).hashCode();
    }
}
