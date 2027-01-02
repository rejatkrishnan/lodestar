package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import java.util.List;

/** What is around a robot: the walls and everything that stands on the field, and how far away from its outline each of them is. */
final class Surroundings {
    /** So far the robot reaches from its middle, in inches: ahead and back, to both sides, and to its corners. */
    private final double reach, side, corner;
    private final double wall;
    private final Obstacle[] things;

    /**
     * @param reach how far the robot reaches ahead and back from its middle, in inches, and {@code side} how far to both sides
     * @param wall inches from the middle of the field to its walls
     */
    Surroundings(double reach, double side, double wall, List<Obstacle> things) {
        this.reach = reach;
        this.side = side;
        this.wall = wall;
        this.things = things.toArray(new Obstacle[0]);
        corner = Math.sqrt(reach * reach + side * side);
    }

    /**
     * Inches between the robot and each thing when it stands there, and to the walls at the end. Below 0, so many inches of it are inside of
     * something. Where one of its corners points at another one, it may be a little farther away.
     */
    double[] each(Pose there) {
        double c = Math.cos(there.heading), s = Math.sin(there.heading);
        double[] all = new double[things.length + 1];
        for (int i = 0; i < things.length; i++) all[i] = things[i].clearance(there.x, there.y, c, s, reach, side);
        all[things.length] = toWall(there.x, there.y, c, s);
        return all;
    }

    /** Inches between the robot and the closest thing if it stands there, or {@code most} if nothing is that close. The walls don't count. */
    double room(double x, double y, double heading, double most) {
        double c = Math.cos(heading), s = Math.sin(heading), room = most;
        for (Obstacle o : things) {
            double dx = o.x - x, dy = o.y - y, far = room + o.farthest + corner;
            if (far > 0 && dx * dx + dy * dy < far * far) room = Math.min(room, o.clearance(x, y, c, s, reach, side));
        }
        return room;
    }

    /** Nobody knows where something is any better than to so many inches. */
    private static final double HARDLY = 0.1;

    private double toWall(double x, double y, double c, double s) {
        double ac = Math.abs(c), as = Math.abs(s);
        return wall - Math.max(Math.abs(x) + reach * ac + side * as, Math.abs(y) + reach * as + side * ac);
    }

    /** Inches between the robot and something that it doesn't touch, exactly. */
    private double inches(Obstacle o, double x, double y, double c, double s) {
        double least = Double.MAX_VALUE, x0 = x - reach * c + side * s, y0 = y - reach * s - side * c; // its back right corner
        for (int i = 0; i < 4; i++) { // back right to front right, front left, back left and back right
            double go = 2 * (i % 2 == 0 ? reach : side), wx = i % 2 == 0 ? c : -s, wy = i % 2 == 0 ? s : c, sign = i < 2 ? 1 : -1;
            double x1 = x0 + sign * go * wx, y1 = y0 + sign * go * wy;
            least = Math.min(least, o.distanceToLine(x0, y0, x1, y1));
            x0 = x1;
            y0 = y1;
        }
        return least;
    }

    /**
     * How far the robot has to stay away from everything on a way. Something may be closer than that where the way begins or ends. There the robot
     * may be as close to that one thing, but not to another one: next to another robot, it still must not touch the HIVE.
     */
    final class Limits implements Turning.Room {
        private final double most, atWall, away, length;
        private final double[] start, goal;
        private final boolean touches; // whether it may touch something that is no wall when it misses a limit

        /**
         * @param most so many inches from everything, and {@code atWall} from the walls
         * @param away so much more room the robot has to have for each inch from both ends of the way, if it has less there
         * @param start what {@link #each} says for the start, and {@code goal} for the goal, or null if it doesn't matter where the way ends
         * @param length how long the way is
         */
        Limits(double most, double atWall, double away, double[] start, double[] goal, double length) {
            this(most, atWall, away, start, goal, length, true);
        }

        /** @param touches false if it must not touch anything but a wall, unless it does so at the start or at the goal anyway */
        Limits(double most, double atWall, double away, double[] start, double[] goal, double length, boolean touches) {
            this.touches = touches;
            this.most = most;
            this.atWall = atWall;
            this.away = away;
            this.start = start;
            this.goal = goal;
            this.length = length;
        }

        private double needs(int i, double most, double on) {
            double needs = Math.min(most, start[i] + away * on);
            return goal == null ? needs : Math.min(needs, goal[i] + away * (length - on));
        }

        @Override
        public double lacks(double on, double x, double y, double c, double s) {
            double lacks = Math.max(0, needs(things.length, atWall, on) - toWall(x, y, c, s));
            for (int i = 0; i < things.length; i++) {
                Obstacle o = things[i];
                double dx = o.x - x, dy = o.y - y, far = most - lacks + o.farthest + corner;
                if (far > 0 && dx * dx + dy * dy < far * far) lacks = Math.max(lacks, needs(i, most, on) - o.clearance(x, y, c, s, reach, side));
            }
            return lacks;
        }

        /** Whether the robot is far enough away from everything there. It may miss that by so many inches. This is exact, but takes longer. */
        boolean fits(double on, double x, double y, double c, double s, double misses) {
            if (needs(things.length, atWall, on) - toWall(x, y, c, s) > misses) return false;
            for (int i = 0; i < things.length; i++) {
                Obstacle o = things[i];
                double dx = o.x - x, dy = o.y - y, far = most - misses + o.farthest + corner;
                if (far <= 0 || dx * dx + dy * dy >= far * far) continue;
                double least = needs(i, most, on) - misses, has = o.clearance(x, y, c, s, reach, side);
                if (!touches && least < 0) least = Math.max(least, Math.min(0, goal == null ? start[i] : Math.min(start[i], goal[i])) - HARDLY);
                if (has < least && (has <= 0 || inches(o, x, y, c, s) < least)) return false;
            }
            return true;
        }
    }
}
