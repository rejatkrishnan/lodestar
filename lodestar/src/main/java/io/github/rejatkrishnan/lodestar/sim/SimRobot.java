package io.github.rejatkrishnan.lodestar.sim;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;

/** Another robot on the simulated field. It drives from point to point and cannot be driven through. */
public final class SimRobot {
    /** Half the size of the round robot it is simulated as, in inches. */
    public static final double RADIUS = 9;

    public double x, y, vx, vy;
    /** Inches per second. */
    public double speed = 35;
    /** How much it gives way when somebody runs into it: 0.5 for as much as the one who does, 0 if nothing can move it. */
    public double givesWay = 0.5;
    /** Hits so far, and how hard the worst one was in inches per second. */
    public int hits;
    public double hardest;
    /** Hits where the other robot, the one being tested, was the one that drove into this one. */
    public int caused;

    private final Vec2[] route;
    private final double[] waits;
    private int next = 1;
    private double waited, sinceTouch = 9;
    private double halfLength = 9, halfWidth = 9;

    /** @param waits seconds to stand at each point before going on to the next */
    public SimRobot(Vec2[] route, double[] waits) {
        this.route = route;
        this.waits = waits;
        x = route[0].x;
        y = route[0].y;
    }

    /** One that never moves. */
    public static SimRobot parked(double x, double y) {
        return new SimRobot(new Vec2[] {new Vec2(x, y)}, new double[] {0});
    }

    /** Sets the size of the robot it can run into. */
    public SimRobot against(double length, double width) {
        halfLength = length / 2;
        halfWidth = width / 2;
        return this;
    }

    void advance(double dt, MecanumSim sim) {
        double wantX = 0, wantY = 0;
        if (next < route.length) {
            if (waited < waits[next - 1]) waited += dt;
            else {
                double dx = route[next].x - x, dy = route[next].y - y, d = Math.hypot(dx, dy);
                if (d < 1) {
                    next++;
                    waited = 0;
                } else {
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
        touch(dt, sim);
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
