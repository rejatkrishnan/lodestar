package io.github.rejatkrishnan.lodestar.sim;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import java.util.Collections;
import java.util.List;
import java.util.Random;

/** Another robot on the simulated field. It drives from point to point and cannot be driven through. */
public final class SimRobot {
    /** Half the size of the round robot it is simulated as, in inches. */
    public static final double RADIUS = 9;

    /** For a camera it is a square one with sides of twice as many inches. */
    static final double HALF_SIDE = 8;

    public double x, y, vx, vy;

    /** Where its front points, in radians. It never turns. */
    double heading;

    /** Inches per second. */
    public double speed = 35;
    /** How much it gives way when somebody runs into it: 0.5 for as much as the one who does, 0 if nothing can move it. */
    public double givesWay = 0.5;
    /** Hits so far, and how hard the worst one was in inches per second. */
    public int hits;
    public double hardest;
    /** Hits where the other robot, the one being tested, was the one that drove into this one. */
    public int caused;

    /** One that wanders keeps so many inches away from whatever stands on the field, and brakes when it is so near to the robot being tested. */
    private static final double AWAY = 11, BRAKES = 29;

    private final Vec2[] route;
    private final double[] waits;
    private int next = 1;

    // Only for one that wanders. It can't drive through these things and robots, and goes somewhere else when it gets nowhere for so many seconds.
    private Random random;
    private List<Obstacle> field = Collections.emptyList();
    private List<SimRobot> crowd = Collections.emptyList();
    private double patience, stuck, closest;

    private double waited, sinceTouch = 9;
    private double halfLength = 9, halfWidth = 9;

    /** @param waits seconds to stand at each point before going on to the next */
    public SimRobot(Vec2[] route, double[] waits) {
        this.route = route;
        this.waits = waits;
        x = route[0].x;
        y = route[0].y;
        heading = x + y; // any will do
    }

    /** One that never moves. */
    public static SimRobot parked(double x, double y) {
        return new SimRobot(new Vec2[] {new Vec2(x, y)}, new double[] {0});
    }

    /**
     * One that goes from place to place, rests at some of them, and doesn't drive into the robot being tested. It begins far away from that.
     *
     * @param field what it drives around
     * @param crowd other ones that it can't drive through
     */
    static SimRobot wandering(List<Obstacle> field, List<SimRobot> crowd, Pose tested, long seed) {
        Random random = new Random(seed);
        Vec2 from = null;
        while (from == null || Math.hypot(from.x - tested.x, from.y - tested.y) < 36) from = free(field, null, random);
        SimRobot it = new SimRobot(new Vec2[] {from, from}, new double[] {0});
        it.random = random;
        it.field = field;
        it.crowd = crowd;
        it.patience = 1 + 2 * random.nextDouble();
        return it;
    }

    /** Any place, but one where it can drive straight to from here. */
    private static Vec2 free(List<Obstacle> field, Vec2 here, Random random) {
        for (int i = 0; i < 100; i++) {
            Vec2 p = new Vec2(120 * random.nextDouble() - 60, 120 * random.nextDouble() - 60);
            boolean free = true;
            for (Obstacle o : field) free = free && isFree(o, here == null ? p : here, p);
            if (free) return p;
        }
        return here;
    }

    private static boolean isFree(Obstacle o, Vec2 from, Vec2 to) {
        double least = Math.min(AWAY, o.distanceTo(from.x, from.y) - 0.1); // it may have been pushed there
        for (double way = 0; way <= 1; way += 0.02) {
            if (o.distanceTo(from.x + way * (to.x - from.x), from.y + way * (to.y - from.y)) < least) return false;
        }
        return o.distanceTo(to.x, to.y) > AWAY;
    }

    /** Decides where to go once it is there, or gets nowhere. */
    private void wander(double dt) {
        double left = Math.hypot(route[1].x - x, route[1].y - y);
        boolean there = next == 2;
        if (waited < waits[0] || left < closest - 0.5) {
            closest = left;
            stuck = 0;
        } else stuck += dt;
        if (!there && stuck < patience) return;
        route[0] = new Vec2(x, y);
        route[1] = free(field, route[0], random);
        waits[0] = there && random.nextDouble() < 0.4 ? 1 + 3 * random.nextDouble() : route[1] == route[0] ? 1 : 0;
        next = 1;
        waited = stuck = 0;
        closest = Double.MAX_VALUE;
    }

    /** Whether it would run into the robot being tested if it went on in this direction. Somebody sits at the sticks of this one, too. */
    private boolean seesAhead(Pose tested, double ux, double uy) {
        double dx = tested.x - x, dy = tested.y - y;
        return random != null && dx * ux + dy * uy > 0 && Math.hypot(dx, dy) < BRAKES;
    }

    /** Sets the size of the robot it can run into. */
    public SimRobot against(double length, double width) {
        halfLength = length / 2;
        halfWidth = width / 2;
        return this;
    }

    void advance(double dt, MecanumSim sim) {
        double wantX = 0, wantY = 0;
        if (random != null) wander(dt);
        if (next < route.length) {
            if (waited < waits[next - 1]) waited += dt;
            else {
                double dx = route[next].x - x, dy = route[next].y - y, d = Math.hypot(dx, dy);
                if (d < 1) {
                    next++;
                    waited = 0;
                } else if (!seesAhead(sim.truePose(), dx / d, dy / d)) {
                    double v = Math.min(speed, Math.sqrt(2 * 80 * d));
                    wantX = dx / d * v;
                    wantY = dy / d * v;
                }
            }
        }
        double ax = wantX - vx, ay = wantY - vy, a = Math.hypot(ax, ay), most = 100 * dt;
        if (a > most) {
            ax *= most / a;
            ay *= most / a;
        }
        vx += ax;
        vy += ay;
        x += vx * dt;
        y += vy * dt;
        for (int i = 0; i < crowd.size(); i++) giveWay(crowd.get(i));
        for (int i = 0; i < field.size(); i++) giveWay(field.get(i));
        touch(dt, sim);
    }

    /** Two that meet push each other aside. The other one does the same. */
    private void giveWay(SimRobot other) {
        double dx = x - other.x, dy = y - other.y, d = Math.hypot(dx, dy);
        if (d >= 2 * RADIUS || d < 1e-6) return;
        x += dx / d * (RADIUS - d / 2);
        y += dy / d * (RADIUS - d / 2);
        isHeld(dx / d, dy / d, (vx + other.vx) / 2, (vy + other.vy) / 2);
    }

    private void giveWay(Obstacle o) {
        double d = o.distanceTo(x, y), small = 0.01;
        if (d >= RADIUS) return;
        double nx = (o.distanceTo(x + small, y) - d) / small, ny = (o.distanceTo(x, y + small) - d) / small;
        x += nx * (RADIUS - d);
        y += ny * (RADIUS - d);
        isHeld(nx, ny, 0, 0);
    }

    /** Something that moves this fast is in its way, and pushes in the direction (nx, ny). So it can't be faster than that against this direction. */
    private void isHeld(double nx, double ny, double itsVx, double itsVy) {
        double away = (vx - itsVx) * nx + (vy - itsVy) * ny;
        if (away >= 0) return;
        vx -= away * nx;
        vy -= away * ny;
    }

    private void touch(double dt, MecanumSim sim) {
        sinceTouch += dt;
        Pose p = sim.truePose();
        double c = Math.cos(p.heading), s = Math.sin(p.heading), dx = x - p.x, dy = y - p.y;
        double ahead = dx * c + dy * s, left = -dx * s + dy * c;
        double nearA = Math.max(-halfLength, Math.min(halfLength, ahead));
        double nearL = Math.max(-halfWidth, Math.min(halfWidth, left));
        double gapA = ahead - nearA, gapL = left - nearL, gap = Math.hypot(gapA, gapL);
        if (gap >= RADIUS || gap < 1e-6) return;
        double nx = (gapA * c - gapL * s) / gap, ny = (gapA * s + gapL * c) / gap, deep = RADIUS - gap;
        Twist v = sim.trueVelocity().rotate(p.heading);
        double closing = (v.vx - vx) * nx + (v.vy - vy) * ny;
        if (sinceTouch > 0.5) {
            hits++;
            if (v.vx * nx + v.vy * ny > 6) caused++;
            hardest = Math.max(hardest, closing);
        }
        sinceTouch = 0;
        // Usually both give way by half, and neither keeps moving into the other.
        double ownVx = vx, ownVy = vy, other = 1 - givesWay;
        x += nx * deep * givesWay;
        y += ny * deep * givesWay;
        if (closing > 0) {
            vx += nx * closing * givesWay;
            vy += ny * closing * givesWay;
        }
        sim.pushOut(-nx * deep * other, -ny * deep * other, (ownVx + vx) / 2, (ownVy + vy) / 2);
    }
}
