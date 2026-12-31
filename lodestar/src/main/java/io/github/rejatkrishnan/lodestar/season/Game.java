package io.github.rejatkrishnan.lodestar.season;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.localization.TagSighting;
import io.github.rejatkrishnan.lodestar.plan.BallKind;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.plan.Solid;
import io.github.rejatkrishnan.lodestar.sim.SimBalls;
import io.github.rejatkrishnan.lodestar.sim.SimField;
import java.util.Collections;
import java.util.List;

/**
 * What Lodestar needs to know about a season's game. This is the only thing to write for a new season:
 * copy {@link Biobuzz}, and change the tags and the drawing.
 */
public interface Game {
    /** From the middle of a field to the inside of its walls, in inches. */
    double FIELD_WALL = 70.67;

    /** The game's name, for the dashboard. */
    String name();

    /** Where the AprilTags are. */
    TagMap tags();

    /** Draws the field for the dashboard. */
    void draw(FieldDrawing field);

    /** Puts everything that can move on a simulated field where it is before a match. */
    default void begin(SimField field) {}

    /** Things on the field that a robot has to drive around, for finding routes. */
    default List<Obstacle> obstacles() {
        return Collections.emptyList();
    }

    /** The same for a robot of this height in inches, if there is something that a low one can drive underneath. */
    default List<Obstacle> obstacles(double height) {
        return obstacles();
    }

    /** How many inches a robot may be tall. If a team doesn't say how tall its robot is, it is taken to be that tall. */
    default double tallest() {
        return Double.POSITIVE_INFINITY;
    }

    /**
     * What stands on the field as it really is, apart from the walls. The simulated robot runs into it, and a camera that looks for other robots
     * doesn't take it for one.
     */
    default List<Solid> solids() {
        return Collections.emptyList();
    }

    /** The balls that lie on the floor, for cameras that look for them. It returns the same list each time. */
    default List<BallKind> balls() {
        return Collections.emptyList();
    }

    /**
     * Puts the balls onto a simulated floor that mostly lie there in the middle of a match, and says when this robot takes some of them in, with
     * {@link SimBalls#intake}.
     */
    default void scatter(SimBalls balls, LodestarRobot robot) {}

    /**
     * Where a robot that starts from this place has no business during autonomous, such as the other alliance's side of the field. A way that
     * the robot finds by itself doesn't go there then, unless its program sends it there.
     */
    default List<Obstacle> offLimits(Pose start) {
        return Collections.emptyList();
    }

    /**
     * Where a robot sees this game's tags best and has room to move, in a sentence for the Driver Station, or null. "Lodestar 4: Calibrate
     * Camera" shows it.
     */
    default String cameraPlace() {
        return null;
    }

    /** Takes in the tags in the newest pictures of the cameras, for games in which the tags move. The robot calls this in every loop. */
    default void sees(List<TagSighting> tags, double now) {}

    /** An autonomous begins, so everything stands as the rules say. */
    default void matchBegins() {}

    /** Driver control begins. If the last program ended no longer ago than this, the game goes on from there. */
    default void resume(double seconds) {}

    /**
     * The paths of the ready-made programs for FTC Blocks, as the path maker writes them down, for red. They are what a team sees there before
     * it has saved its own.
     */
    default String pathsForBlocks() {
        return "";
    }
}
