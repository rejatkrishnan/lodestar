package io.github.rejatkrishnan.lodestar.benchmarks;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.path.PathSample;
import java.util.ArrayList;
import java.util.List;

/** Watches one drive from outside, using where the robot truly is and not where it thinks it is. */
final class Run {
    static final double LONGEST = 8;

    /** Within this of the end, and slower than this, counts as there. It also has to stay there. */
    static final double INCHES = 1, DEGREES = 2, SPEED = 2, STAY = 0.25;

    /** Sideways speed a push gives the robot, inches per second. */
    static final double PUSH = 25;

    private final World world;
    private final Path path;
    private final PathSample at = new PathSample();
    private final double began;
    private double along, squares;
    private int count;
    private double inSince = -1;
    private boolean bumped;
    private double bumpedAt;

    /** Seconds until the robot was at the end and stayed. It is {@link #LONGEST} if it never was. */
    double time = LONGEST;
    boolean arrived;

    /** Inches from the line: the most, and the root mean square. */
    double furthest, typical;

    /** Inches past the end, and where it stood half a second after arriving. */
    double overshoot, endInches, endDegrees;

    /** Computer time used by the library itself: for one ordinary loop, and to start the path. */
    double loopMicros, startMicros;

    /** x, y, heading, speed, time, inches from the line and inches along it, every 20 ms, for drawing. */
    final List<double[]> trace = new ArrayList<>();

    /** Seconds after the push and inches from the line, once per loop. */
    final List<double[]> afterPush = new ArrayList<>();

    Run(World world, Path path) {
        this.world = world;
        this.path = path;
        this.began = world.seconds();
    }

    /** Looks once per loop. @return false when there is nothing more to see */
    boolean look() {
        double t = world.seconds() - began;
        Pose p = world.truePose();
        double speed = world.hardware.sim.trueVelocity().speed();
        along = path.closest(p.x, p.y, along, at);
        if (world.shove != 0 && !bumped && along > 0.4 * path.length()) {
            bumped = true;
            bumpedAt = t;
            world.hardware.sim.bump(-at.ty * PUSH * world.shove, at.tx * PUSH * world.shove, 0.6 * world.shove);
        }
        if (world.losesPinpoint && !world.pinpointIsLost && along > 0.5 * path.length()) {
            world.pinpointIsLost = true;
            world.hardware.loseOdometry(2 * LONGEST);
        }
        double off = (p.x - at.x) * -at.ty + (p.y - at.y) * at.tx;
        if (bumped) afterPush.add(new double[] {t - bumpedAt, Math.abs(off)});
        if (along < path.length() - 0.5) {
            furthest = Math.max(furthest, Math.abs(off));
            squares += off * off;
            count++;
        } else {
            overshoot = Math.max(overshoot, (p.x - path.end().x) * at.tx + (p.y - path.end().y) * at.ty);
        }
        if (trace.isEmpty() || t - trace.get(trace.size() - 1)[4] >= 0.02) {
            trace.add(new double[] {p.x, p.y, p.heading, speed, t, off, along});
        }
        endInches = p.distanceTo(path.end());
        endDegrees = Math.abs(p.headingErrorDegrees(path.end()));
        boolean in = endInches < INCHES && endDegrees < DEGREES && speed < SPEED;
        if (!in) {
            inSince = -1;
        } else if (inSince < 0) {
            inSince = t;
        }
        if (inSince >= 0 && t - inSince >= STAY && !arrived) {
            arrived = true;
            time = inSince;
        }
        typical = Math.sqrt(squares / Math.max(1, count));
        return t < LONGEST && !(arrived && t > time + 0.5);
    }
}
