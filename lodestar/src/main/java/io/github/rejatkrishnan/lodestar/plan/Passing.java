package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.path.PathSample;
import java.util.List;
import java.util.function.ToDoubleFunction;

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

    /** To turn on the spot, it needs so many inches of room, and it looks each so many radians. */
    private static final double TURNS = 0.3, EACH = Math.toRadians(5);

    private final Surroundings surroundings;
    private final PathSample at = new PathSample();

    /**
     * @param length how long the robot is, in inches, and {@code width} how wide
     * @param wall inches from the middle of the field to its walls
     */
    public Passing(double length, double width, double wall, List<Obstacle> things) {
        surroundings = new Surroundings(length / 2, width / 2, wall, things);
    }

    /**
     * Whether a robot that stands here has room to turn on the spot. What it is already beside doesn't count, unless that comes closer.
     *
     * @param turn how far, in radians, positive to the left
     * @param pivotForward how many inches in front of its middle the point is that it turns around, and {@code pivotLeft} how many to the left
     */
    public boolean canTurn(Pose here, double turn, double pivotForward, double pivotLeft) {
        return canTurn(here, turn, pivotForward, pivotLeft, 0);
    }

    /** The same for a robot that may push itself off a wall with one of its corners, by so many inches. */
    private boolean canTurn(Pose here, double turn, double pivotForward, double pivotLeft, double pushesOff) {
        double[] now = surroundings.each(here);
        double c = Math.cos(here.heading), s = Math.sin(here.heading);
        double x = here.x + pivotForward * c - pivotLeft * s, y = here.y + pivotForward * s + pivotLeft * c;
        int steps = (int) Math.ceil(Math.abs(turn) / EACH);
        for (int i = 1; i <= steps; i++) {
            double heading = here.heading + turn * i / steps, hc = Math.cos(heading), hs = Math.sin(heading);
            double[] then = surroundings.each(new Pose(x - pivotForward * hc + pivotLeft * hs, y - pivotForward * hs - pivotLeft * hc, heading));
            then[now.length - 1] += pushesOff;
            for (int k = 0; k < now.length; k++) if (then[k] < Math.min(TURNS, now[k]) - CLOSER) return false;
        }
        return true;
    }

    /**
     * How many inches a robot with plain wheels has to go straight ahead until it has room to turn on the spot, or straight back if that is less
     * than 0. It is 0 if the robot has enough room here, and NaN if it finds none. Flat beside a wall, one of its corners may have to push it off.
     *
     * @param faces which way it has to face, if it turns at this place
     * @param round 1 if it turns left, however far that is, -1 if it turns right, and 0 for the shorter way around
     * @param farthest it goes no more than so many inches
     */
    public double makesRoom(Pose here, ToDoubleFunction<Pose> faces, int round, double pivotForward, double pivotLeft, double farthest) {
        double inches = makesRoom(here, faces, round, pivotForward, pivotLeft, farthest, 0);
        return Double.isNaN(inches) ? makesRoom(here, faces, round, pivotForward, pivotLeft, farthest, WayFinder.PUSHES_OFF) : inches;
    }

    private double makesRoom(Pose here, ToDoubleFunction<Pose> faces, int round, double pivotForward, double pivotLeft, double farthest,
            double pushesOff) {
        double[] now = surroundings.each(here);
        boolean[] free = {true, true}; // ahead and back
        double c = Math.cos(here.heading), s = Math.sin(here.heading);
        for (double inches = 0; inches <= farthest; inches += STEP) {
            for (int way = 0; way < (inches == 0 ? 1 : 2); way++) {
                double on = way == 0 ? inches : -inches;
                Pose there = new Pose(here.x + on * c, here.y + on * s, here.heading);
                double[] then = surroundings.each(there);
                for (int k = 0; k < now.length; k++) free[way] &= then[k] >= Math.min(TURNS, now[k]) - CLOSER;
                double turn = Angles.wrap(faces.applyAsDouble(there) - here.heading), other = turn - Math.signum(turn) * 2 * Math.PI;
                if (turn * round < 0) turn = other;
                if (!free[way] || !canTurn(there, turn, pivotForward, pivotLeft, pushesOff)) continue;
                // If it has to turn right around, nobody knows yet which way it goes.
                if (round != 0 || Math.abs(turn) < Math.PI - 2 * EACH || canTurn(there, other, pivotForward, pivotLeft, pushesOff)) return on;
            }
        }
        return Double.NaN;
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
