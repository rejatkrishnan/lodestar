package io.github.rejatkrishnan.lodestar.plan;

import java.util.List;

/** Looks for other robots. A camera, a distance sensor, or whatever a team thinks of. */
public interface RobotWatcher {
    /** Tells a wall or a part of the field from a robot. */
    interface Field {
        /** Is the spot seen at {@code time}, in inches ahead and left of this robot's center, part of the field? */
        boolean contains(double time, double ahead, double left);
    }

    /**
     * Adds what was seen since the last call. It is called on every loop, so it must return at once.
     *
     * @return true when there was a new picture, even one with nothing in it
     */
    boolean collect(List<RobotSighting> out, Field field);

    /** Can this place, in inches from this robot's center, be seen? It lets an empty picture count as "gone". */
    boolean canSee(double ahead, double left);

    /**
     * Would it notice a robot whose middle is at this place, in inches from this robot's center? It is enough when a part of it can be seen, and
     * a robot that is too close to see its lower end still hides the floor further away.
     */
    default boolean notices(double ahead, double left) {
        for (double further = 1; further < 4; further *= 1.5) if (canSee(further * ahead, further * left)) return true;
        return false;
    }

    /** False for a camera that is tilted up too far to see the floor in front of the robot, or whose lens nobody knows yet. */
    default boolean sees() {
        return true;
    }

    /** The match has begun, so there may be other robots in front of the camera from now on. */
    default void matchStarted() {}

    default void close() {}
}
