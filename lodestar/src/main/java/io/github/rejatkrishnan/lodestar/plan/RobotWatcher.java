package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import java.util.Collections;
import java.util.List;

/** Looks for other robots. A camera, a distance sensor, or whatever a team thinks of. */
public interface RobotWatcher {
    /** Tells a wall or a part of the field from a robot. */
    interface Field {
        /** Is the spot seen at {@code time}, in inches ahead and left of this robot's center, part of the field? */
        boolean contains(double time, double ahead, double left);

        /** The same for something that is further away than it looks, because the camera points a little too low. Then it may be a wall. */
        default boolean mayBeWall(double time, double ahead, double left) {
            return contains(time, ahead, left);
        }

        /**
         * Is there something of the field that leans, such as a leg of a frame, where the line of sight from this camera to that spot goes?
         * It hides the floor behind it, and looks as if it stood there.
         */
        default boolean leansThere(double time, CameraMount camera, double ahead, double left) {
            return false;
        }

        /** False for something in a picture that is far enough away to be a wall, seen by a camera that points a little too low. */
        default boolean isRobot(RobotSighting sighting) {
            return true;
        }

        /** Where this robot was at some time, or null as long as nobody knows. */
        default Pose robotAt(double time) {
            return null;
        }

        /** The kinds of balls to look for. If nobody wants to know, there are none. */
        default List<BallKind> balls() {
            return Collections.emptyList();
        }

        /**
         * How many inches the wall of the field is away from a place on it, in this direction, or NaN if something else that is known may stand in
         * between. Every thread may ask this.
         */
        default double wallBehind(double x, double y, double ux, double uy) {
            return Double.NaN;
        }
    }

    /**
     * Adds what was seen since the last call. It is called on every loop, so it must return at once.
     *
     * @return true when there was a new picture, even one with nothing in it
     */
    boolean collect(List<RobotSighting> out, Field field);

    /** The balls in the picture that {@link #collect} has just taken in, or null if it doesn't look for any. */
    default BallPicture balls() {
        return null;
    }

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

    /** What is wrong with how it is set up, in words, or null. */
    default String problem() {
        return null;
    }

    default void close() {}
}
