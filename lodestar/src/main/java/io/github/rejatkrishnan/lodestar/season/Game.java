package io.github.rejatkrishnan.lodestar.season;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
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

    /**
     * Where a robot that starts from this place has no business during autonomous, such as the other alliance's side of the field. A way that
     * the robot finds by itself doesn't go there then, unless its program sends it there.
     */
    default List<Obstacle> offLimits(Pose start) {
        return Collections.emptyList();
    }

    /**
     * The paths of the ready-made programs for FTC Blocks, as the path maker writes them down, for red. They are what a team sees there before
     * it has saved its own.
     */
    default String pathsForBlocks() {
        return "";
    }
}
