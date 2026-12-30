package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.path.PathSample;
import java.util.List;

/**
 * Tells how fast the robot may go where it passes something on the field very closely.
 *
 * <p>A way leaves some room beside everything. But another robot may push this one off its way, or hold it beside that. And between another
 * robot and the HIVE, there may only be a narrow gap. So this looks along the next inches of the way: where would the robot be there if it
 * stayed as far beside its way as it is now, and how much room would it have? What it is already beside doesn't slow it down any more. So
 * nobody can hold it at the HIVE by leaning against it.
 */
public final class Passing {
    /** With less room than so many inches the robot goes slower, down to the last speed where it has none. Right below that it may go so fast. */
    private static final double ROOM = 1, FAST = 30, SLOWLY = 4;

    /** It doesn't mind what comes closer by less than so many inches. */
    private static final double CLOSER = 0.1;

    /** It looks so many inches ahead, in steps of so many. That is what the robot needs to get slow from its top speed. */
    private static final double AHEAD = 14, STEP = 1;

    private final Surroundings surroundings;
    private final PathSample at = new PathSample();

    /** @param length how long the robot is, in inches, and {@code width} how wide */
    public Passing(double length, double width, List<Obstacle> things) {
        surroundings = new Surroundings(length / 2, width / 2, Double.MAX_VALUE, things);
    }

    /**
     * How fast the robot may go now, in in/s, or {@code Double.MAX_VALUE} if it has enough room everywhere.
     *
     * @param from how many inches along its way the robot is, and {@code here} where it stands
     * @param brakes how hard it can brake, in in/s^2
     */
    public double fastest(Path way, double from, Pose here, double brakes) {
        way.sample(from, at);
        double dx = here.x - at.x, dy = here.y - at.y, turned = here.heading - at.heading, fastest = Double.MAX_VALUE;
        double enough = surroundings.room(here.x, here.y, here.heading, ROOM) - CLOSER;
        for (double s = STEP; s <= AHEAD && from + s <= way.length(); s += STEP) {
            way.sample(from + s, at);
            double room = surroundings.room(at.x + dx, at.y + dy, at.heading + turned, ROOM);
            if (room >= enough) continue;
            double there = SLOWLY + (FAST - SLOWLY) * Math.max(0, room) / ROOM;
            fastest = Math.min(fastest, Math.sqrt(there * there + 2 * brakes * (s - STEP))); // it may already be that close one step before
        }
        return fastest;
    }
}
