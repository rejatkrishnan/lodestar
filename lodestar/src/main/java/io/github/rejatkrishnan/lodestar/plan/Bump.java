package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import java.util.List;

/**
 * Where somebody stands whom a robot with plain wheels has run into. It only feels that it can't go on, or that something pushes it aside. So it only
 * knows which of its sides touches them. But it may have run into them before, or a camera may have seen them. Then they stand about there, and this
 * place only changes as much as it has to.
 */
public final class Bump {
    /** Of the places where it can touch somebody, this looks at one each so many inches, and each so many degrees around a corner. */
    private static final double INCHES = 1;
    private static final int DEGREES = 5;

    /** Somebody at a corner who stands further around it than this, in degrees, isn't in front any more. */
    private static final int IN_FRONT = 75, BESIDE = 90, BETWEEN = 45;

    /**
     * Since the robot has hit somebody, it has slid along them and turned. So of all the places where it can touch them now, it likes those
     * best that it also touched when it hit them, and where they were never inside of it since then, by more than so many inches. Each of
     * these counts with the square of the inches that it is off, but not more than with the second number.
     */
    private static final double INSIDE = 0.3, AT_MOST = 4, TOUCHED = 3;

    /**
     * How its speed has changed says where somebody has hit it, too: the further beside its middle, the more it turns. It turns less than a
     * robot that slides on ice, by this share, because its wheels hold on to the floor. If it jumps to the side by more than the second
     * number of what it loses of its speed ahead, one of its corners was hit, and then somebody stands about so many degrees around that.
     */
    private static final double TURNS = 0.47, JUMPS = 0.62;
    private static final int AROUND = 25;

    /** So much each of these hints counts, for each square inch: how it turned, where others stand, and that most hits are near the middle. */
    private static final double TURNED = 0.022, KNOWN = 0.11, MIDDLE = 0.01;

    /** It looks at one place each so many inches, and each so many degrees around a corner. */
    private static final double FINE = 0.5;
    private static final int FINE_DEGREES = 3;

    private final double ahead, left, thick, same;

    /**
     * @param length and {@code width} of the robot, in inches
     * @param thick so many inches from the middle of the other one to its outside
     * @param same if it would stand more inches than this from where it stood before, it is somebody else
     */
    public Bump(double length, double width, double thick, double same) {
        ahead = length / 2;
        left = width / 2;
        this.thick = thick;
        this.same = same;
    }

    /**
     * Somebody stands in front of the robot.
     *
     * @param way 1 if it drives ahead, and -1 if it drives back: then it is behind the robot
     * @param known where others stand, as far as the robot knows
     */
    public Vec2 inFront(Pose robot, double way, List<Vec2> known) {
        Closest it = new Closest(robot, known);
        for (double y = -left; y <= left; y += INCHES) it.maybe(way * (ahead + thick), y);
        for (int i = 0; i <= IN_FRONT; i += DEGREES) for (int side = -1; side <= 1; side += 2) it.maybe(way, side, i);
        return it.or(way * (ahead + thick), 0);
    }

    /**
     * Somebody has stopped the robot, or has pushed it aside, and it has felt how it hit them.
     *
     * @param way 1 if it drove ahead, and -1 if it drove back
     * @param known where others stand, as far as the robot knows
     */
    public Vec2 felt(Pose robot, double way, Jolt jolt, List<Vec2> known) {
        return new Felt(robot, way, jolt, known).best;
    }

    /**
     * Somebody has pushed the robot aside, and stands at one of its corners in front, or further back on that side.
     *
     * @param side 1 for the left side of the robot, and -1 for the right one
     */
    public Vec2 atCorner(Pose robot, double way, double side, List<Vec2> known) {
        Closest it = new Closest(robot, known);
        for (int i = 0; i <= BESIDE; i += DEGREES) it.maybe(way, side, i);
        for (double x = 0; x < ahead; x += INCHES) it.maybe(way * x, side * (left + thick));
        return it.or(way * (ahead + thick * Math.cos(Math.toRadians(BETWEEN))), side * (left + thick * Math.sin(Math.toRadians(BETWEEN))));
    }

    /** One of its corners has hit somebody when the robot turned. */
    public Vec2 turningInto(Pose robot, double way, double side, List<Vec2> known) {
        Closest it = new Closest(robot, known);
        for (int i = 0; i <= BESIDE; i += DEGREES) it.maybe(way, side, i);
        return it.or(way * ahead, side * (left + thick));
    }

    /** Of all the places where the other one may stand, the one that fits best to what the robot has felt. */
    private final class Felt {
        private final Pose robot;
        private final double way;
        private final Jolt jolt;
        private final List<Vec2> known;
        private final Vec2 turned; // where somebody would stand because of how the robot has turned
        private Vec2 best;
        private double least = Double.MAX_VALUE;

        Felt(Pose robot, double way, Jolt jolt, List<Vec2> known) {
            this.robot = robot;
            this.way = way;
            this.jolt = jolt;
            this.known = known;
            Twist its = jolt.change();
            double lost = -its.vx * way, aside = its.vy * way, side = its.omega > 0 ? 1 : -1;
            double beside = its.omega * 4 * (ahead * ahead + left * left) / 12 / Math.sqrt(lost * lost + aside * aside) / TURNS;
            double a = Math.toRadians(AROUND);
            boolean corner = -aside * side > JUMPS * Math.abs(lost);
            double x = ahead + thick * (corner ? Math.cos(a) : 1);
            double y = corner ? side * (left + thick * Math.sin(a)) : Math.max(-left, Math.min(left, beside));
            turned = jolt.hit().plusLocal(new Pose(way * x, way * y, 0)).position();
            for (double to = 0; to <= left; to += FINE) for (int i = -1; i <= 1; i += 2) maybe(way * (ahead + thick), i * to, to);
            for (int i = FINE_DEGREES; i <= BESIDE; i += FINE_DEGREES) {
                double is = Math.toRadians(i);
                for (int k = -1; k <= 1; k += 2) maybe(way * (ahead + thick * Math.cos(is)), k * (left + thick * Math.sin(is)), left + thick * is);
            }
        }

        /** As the robot sees it: so many inches ahead, and to the left. That is so many inches along its outline from the middle of its front. */
        private void maybe(double x, double y, double from) {
            Vec2 it = robot.plusLocal(new Pose(x, y, 0)).position();
            double lacks = MIDDLE * from * from + TURNED * Math.pow(it.distanceTo(turned), 2), nearest = same;
            for (Vec2 k : known) nearest = Math.min(nearest, k.distanceTo(it));
            if (nearest < same) lacks += KNOWN * nearest * nearest;
            lacks += TOUCHED * off(Math.abs(away(jolt.hit(), it)));
            for (int i = 0; i < jolt.count() && lacks < least; i++) lacks += off(-away(jolt.place(i), it));
            if (lacks >= least) return;
            least = lacks;
            best = it;
        }

        private double off(double inches) {
            double more = Math.max(0, inches - INSIDE);
            return Math.min(AT_MOST, more * more);
        }

        /** Inches between the robot at that place and somebody in the middle of that one. Below 0, they are inside of it. */
        private double away(Pose there, Vec2 middle) {
            double c = Math.cos(there.heading), s = Math.sin(there.heading), dx = middle.x - there.x, dy = middle.y - there.y;
            double x = Math.abs(dx * c + dy * s) - ahead, y = Math.abs(dy * c - dx * s) - left, ox = Math.max(0, x), oy = Math.max(0, y);
            return Math.sqrt(ox * ox + oy * oy) + Math.min(0, Math.max(x, y)) - thick;
        }
    }

    /** Of all the places where the other one may stand, the one that is closest to where the robot thought that somebody stands. */
    private final class Closest {
        private final Pose robot;
        private final List<Vec2> known;
        private Vec2 best;
        private double least = same;

        Closest(Pose robot, List<Vec2> known) {
            this.robot = robot;
            this.known = known;
        }

        /** So many degrees around one of the corners: 0 is right in front of it, and 90 beside it. */
        void maybe(double way, double side, int degrees) {
            double a = Math.toRadians(degrees);
            maybe(way * (ahead + thick * Math.cos(a)), side * (left + thick * Math.sin(a)));
        }

        /** As the robot sees it: so many inches ahead, and to the left. */
        void maybe(double x, double y) {
            Vec2 it = robot.plusLocal(new Pose(x, y, 0)).position();
            for (Vec2 k : known) {
                double far = k.distanceTo(it);
                if (far >= least) continue;
                least = far;
                best = it;
            }
        }

        Vec2 or(double x, double y) {
            return best != null ? best : robot.plusLocal(new Pose(x, y, 0)).position();
        }
    }
}
