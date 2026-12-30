package io.github.rejatkrishnan.lodestar.sim;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.plan.BallKind;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.plan.Solid;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/**
 * Balls on the floor of the simulated field. They roll, slow down, bounce off whatever they meet, and robots push them around. One that gets to the
 * intake of the robot while it runs goes in. All in inches and seconds.
 *
 * <p>How much they bounce and how soon they stop are guesses, because nobody has measured it. And no ball is heavy enough to slow a robot down.
 */
public final class SimBalls {
    /** One of them. */
    public static final class Ball {
        public final BallKind kind;
        public double x, y, vx, vy;
        private double slips; // the intake has just lost it, and can't take it again for so many seconds

        private Ball(BallKind kind, double x, double y) {
            this.kind = kind;
            this.x = x;
            this.y = y;
        }

        private double radius() {
            return kind.thick / 2;
        }

        private boolean rolls() {
            return vx != 0 || vy != 0;
        }
    }

    /** What takes balls into the robot. */
    public static class Intake {
        /** Inches from its left end to its right end. */
        public double width = 11;

        /** Where it is, in degrees: 0 in front of the robot, 90 on its left side, 180 behind. */
        public double faces;

        /** It needs so many seconds for a ball. */
        public double each = 0.12;

        /** It loses this share of the balls, because they jump away from it. When the robot is faster than so many in/s, it loses more of them. */
        public double loses = 0.05, tooFast = 35;

        /** Whether it runs now. */
        public boolean runs() {
            return false;
        }

        /** Whether a ball of this kind fits into it, and there is still room in the robot. */
        public boolean hasRoom(BallKind kind) {
            return true;
        }

        /** This one is inside now. */
        public void took(BallKind kind) {}
    }

    /** It moves them in steps of so many seconds. */
    private static final double STEP = 0.004;

    /** Nothing further above the floor than so many inches is in their way. */
    private static final double LOW = 3;

    /** On the floor they lose so many in/s in each second. */
    private static final double SLOWS = 15;

    /** After they have met something, this share of their speed is left: a wall, another ball, a robot. */
    private static final double WALL = 0.5, BALL = 0.5, ROBOT = 0.2;

    /**
     * The intake takes a ball whose middle is up to so many inches beside its ends, and up to so many inches further away than touching. Between the
     * front of the robot and a wall, a ball gets up to so many inches inside.
     */
    private static final double BESIDE = -0.7, REACHES = 0.3, INSIDE = 3;

    /** One that the intake loses jumps away with up to so many in/s, and up to so many radians to the side. */
    private static final double JUMPS = 30, ASIDE = 0.7, SLIPS = 0.3;

    /** All of them. */
    public final List<Ball> all = new ArrayList<>();
    public Intake intake = new Intake();
    private final SimHardware world;
    private final Random random;
    private final List<Obstacle> field = new ArrayList<>();
    private int looked; // at so many of the things on it
    private double ahead; // it is so many seconds ahead of the world
    private double busy; // the intake needs so many more seconds for the last one

    SimBalls(SimHardware world, long seed) {
        this.world = world;
        this.random = new Random(seed);
    }

    /** One more lies there. */
    public Ball add(BallKind kind, double x, double y) {
        Ball b = new Ball(kind, x, y);
        all.add(b);
        return b;
    }

    /** Finds out what stands on the field, as far as it is in the way of a ball. */
    private void lookAround() {
        List<Solid> solids = world.sim.solids();
        for (; looked < solids.size(); looked++) {
            Obstacle its = solids.get(looked).below(LOW);
            if (its != null) field.add(its);
        }
    }

    /** How a camera sees them. */
    void addTo(List<Solid> things) {
        for (Ball b : all) things.add(Solid.ball(b.x, b.y, b.kind));
    }

    void advance(double seconds) {
        if (all.isEmpty()) return;
        lookAround();
        for (ahead -= seconds; ahead < 0; ahead += STEP) step();
    }

    private void step() {
        busy = Math.max(0, busy - STEP);
        for (int i = all.size() - 1; i >= 0; i--) {
            Ball b = all.get(i);
            b.slips = Math.max(0, b.slips - STEP);
            if (b.rolls()) rolls(b);
            if (isTaken(b)) all.remove(i);
        }
        for (int i = 0; i < all.size(); i++) {
            Ball b = all.get(i);
            for (SimRobot o : world.others) bounce(b, o.x, o.y, SimRobot.RADIUS, o.vx, o.vy, ROBOT);
            if (!b.rolls()) continue;
            for (int k = 0; k < all.size(); k++) if (k != i && (k > i || !all.get(k).rolls())) meet(b, all.get(k));
            for (Obstacle o : field) meet(b, o);
            staysInside(b);
        }
    }

    private static void rolls(Ball b) {
        double speed = Math.hypot(b.vx, b.vy), left = Math.max(0, 1 - SLOWS * STEP / speed);
        b.vx *= left;
        b.vy *= left;
        b.x += b.vx * STEP;
        b.y += b.vy * STEP;
    }

    private void staysInside(Ball b) {
        double most = world.sim.wall() - b.radius();
        if (Math.abs(b.x) > most) {
            if (b.x * b.vx > 0) b.vx *= -WALL;
            b.x = Math.copySign(most, b.x);
        }
        if (Math.abs(b.y) > most) {
            if (b.y * b.vy > 0) b.vy *= -WALL;
            b.y = Math.copySign(most, b.y);
        }
    }

    /** Something at a place that may move pushes the ball away. */
    private static void bounce(Ball b, double x, double y, double radius, double vx, double vy, double left) {
        double dx = b.x - x, dy = b.y - y, touches = radius + b.radius(), away = Math.hypot(dx, dy);
        if (away >= touches || away == 0) return;
        dx /= away;
        dy /= away;
        b.x += (touches - away) * dx;
        b.y += (touches - away) * dy;
        double into = (vx - b.vx) * dx + (vy - b.vy) * dy;
        if (into <= 0) return;
        b.vx += (1 + left) * into * dx;
        b.vy += (1 + left) * into * dy;
    }

    private static void meet(Ball b, Obstacle o) {
        double away = o.distanceTo(b.x, b.y), small = 0.01;
        if (away >= b.radius()) return;
        double nx = (o.distanceTo(b.x + small, b.y) - away) / small, ny = (o.distanceTo(b.x, b.y + small) - away) / small, n = Math.hypot(nx, ny);
        if (n < 0.5) return; // deep inside
        bounce(b, b.x - away * nx / n, b.y - away * ny / n, 0, 0, 0, WALL);
    }

    /** Two balls meet. The larger one is heavier. */
    private static void meet(Ball a, Ball b) {
        double dx = b.x - a.x, dy = b.y - a.y, touches = a.radius() + b.radius(), away2 = dx * dx + dy * dy;
        if (away2 >= touches * touches || away2 == 0) return;
        double away = Math.sqrt(away2), share = a.kind.thick * a.kind.thick / (a.kind.thick * a.kind.thick + b.kind.thick * b.kind.thick);
        dx /= away;
        dy /= away;
        double deep = touches - away, into = (1 + BALL) * ((a.vx - b.vx) * dx + (a.vy - b.vy) * dy);
        a.x -= (1 - share) * deep * dx;
        a.y -= (1 - share) * deep * dy;
        b.x += share * deep * dx;
        b.y += share * deep * dy;
        if (into <= 0) return;
        a.vx -= (1 - share) * into * dx;
        a.vy -= (1 - share) * into * dy;
        b.vx += share * into * dx;
        b.vy += share * into * dy;
    }

    /** The robot pushes a ball away that it touches, unless its intake takes that in. */
    private boolean isTaken(Ball b) {
        Pose p = world.sim.truePose();
        double dx = b.x - p.x, dy = b.y - p.y, front = world.sim.length() / 2, side = world.sim.width() / 2, r = b.radius();
        if (dx * dx + dy * dy > (front + side + r) * (front + side + r)) return false;
        double c = Math.cos(p.heading), s = Math.sin(p.heading), its = dx * c + dy * s, left = dy * c - dx * s;
        Twist v = world.sim.trueVelocity();
        double faces = Math.toRadians(intake.faces), ux = Math.cos(faces), uy = Math.sin(faces), reach = Math.abs(ux) > 0.5 ? front : side;
        double away = its * ux + left * uy - reach, aside = Math.abs(left * ux - its * uy), speed = v.vx * ux + v.vy * uy;
        boolean atIntake = away > -INSIDE && away < r + REACHES && aside < intake.width / 2 + BESIDE;
        if (atIntake && b.slips == 0 && intake.runs() && intake.hasRoom(b.kind)) {
            if (busy > 0) { // it holds this one until its turn comes
                b.vx = v.vx * c - v.vy * s;
                b.vy = v.vx * s + v.vy * c;
                return false;
            }
            busy = intake.each;
            if (random.nextDouble() >= intake.loses + Math.max(0, speed - intake.tooFast) / 60) {
                intake.took(b.kind);
                return true;
            }
            double way = p.heading + faces + ASIDE * (2 * random.nextDouble() - 1), fast = Math.max(0, speed) + JUMPS * random.nextDouble();
            b.vx = fast * Math.cos(way);
            b.vy = fast * Math.sin(way);
            b.slips = SLIPS;
        }
        double px = Math.max(-front, Math.min(front, its)), py = Math.max(-side, Math.min(side, left)), nx = its - px, ny = left - py;
        double gap = Math.hypot(nx, ny);
        if (gap >= r) return false;
        if (gap == 0) { // its middle is inside, so it gets out where that is closest
            double toFront = front - Math.abs(its), toSide = side - Math.abs(left);
            if (toFront < toSide) nx = Math.copySign(1, its);
            else ny = Math.copySign(1, left);
            gap = -Math.min(toFront, toSide);
        } else {
            nx /= gap;
            ny /= gap;
        }
        its += (r - gap) * nx;
        left += (r - gap) * ny;
        double bx = b.vx * c + b.vy * s, by = b.vy * c - b.vx * s;
        double into = (v.vx - v.omega * py - bx) * nx + (v.vy + v.omega * px - by) * ny;
        if (into > 0) {
            bx += (1 + ROBOT) * into * nx;
            by += (1 + ROBOT) * into * ny;
        }
        b.x = p.x + its * c - left * s;
        b.y = p.y + its * s + left * c;
        b.vx = bx * c - by * s;
        b.vy = bx * s + by * c;
        return false;
    }
}
