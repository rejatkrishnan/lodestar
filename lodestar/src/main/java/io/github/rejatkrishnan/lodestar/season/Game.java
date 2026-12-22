package io.github.rejatkrishnan.lodestar.season;

import io.github.rejatkrishnan.lodestar.localization.TagMap;

/**
 * What Lodestar needs to know about a season's game. This is the only thing to write for a new season:
 * copy {@link Biobuzz}, and change the tags and the drawing.
 */
public interface Game {
    /** The game's name, for the dashboard. */
    String name();

    /** Where the AprilTags are. */
    TagMap tags();

    /** Draws the field for the dashboard. */
    void draw(FieldDrawing field);
}
