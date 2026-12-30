package io.github.rejatkrishnan.lodestar.plan;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import java.util.List;

/**
 * For a robot that somebody drives by hand: right before it would run into something that stands on the field, it slows down to a crawl. Only the
 * part of its speed that goes there gets less, so it slides along things instead of getting stuck, and it is as fast as ever when it only passes
 * them. It never stops all the way, because the robot may be a little off about its own place, and then the driver knows better.
 */
public final class BrakeAssist {
    /** With so many inches per second it may still touch something. */
    private static final double CRAWL = 8;

    /** It crawls already so many inches before that. It doesn't slow down at all for what it passes at a distance of so many more. */
    private static final double ROOM = 1.5, PASSES = 1.5;

    /** It brakes with so many in/s^2. All wheels can do that, and a robot that tips easily uses less of what it has. */
    private static final double BRAKES = 120, SHARE = 0.7;

    /** So many seconds pass until the wheels do what they are told. */
    private static final double LATE = 0.05;

    /** To find out which way things come closer, it moves the robot by so many inches or radians in its mind. */
    private static final double STEP = 0.01;

    /** What is left of the driver's wish, in inches and radians per second. The speeds are along the field. */
    private double vx, vy, omega;

    /**
     * @param wantsX how fast the driver wants to go, along the field
     * @param now the speed of the robot, along the field
     * @param hardest the hardest push that the robot may get, in in/s^2
     */
    public void limit(double wantsX, double wantsY, double turns, Pose robot, Twist now, double length, double width, List<Obstacle> all, double hardest) {
        vx = wantsX;
        vy = wantsY;
        omega = turns;
        double brakes = Math.min(BRAKES, SHARE * hardest), reach = length / 2, side = width / 2, corner = Math.sqrt(reach * reach + side * side);
        double fast = Math.abs(vx) + Math.abs(vy) + corner * Math.abs(omega), far = ROOM + fast * fast / (2 * brakes) + corner + LATE * now.speed();
        double c = Math.cos(robot.heading), s = Math.sin(robot.heading), cTurned = c - STEP * s, sTurned = s + STEP * c;
        for (int again = 0; again < 2; again++) { // whatever slides along one thing may then get to the next one
            for (int i = 0; i < all.size(); i++) {
                Obstacle thing = all.get(i);
                if (thing.isAway(robot.x, robot.y, far)) continue;
                double inches = thing.clearance(robot.x, robot.y, c, s, reach, side);
                double alongX = (thing.clearance(robot.x + STEP, robot.y, c, s, reach, side) - inches) / STEP;
                double alongY = (thing.clearance(robot.x, robot.y + STEP, c, s, reach, side) - inches) / STEP;
                double turning = (thing.clearance(robot.x, robot.y, cTurned, sTurned, reach, side) - inches) / STEP;
                double comes = -(alongX * now.vx + alongY * now.vy) + Math.max(0, -turning * now.omega);
                double left = inches - ROOM - LATE * Math.max(0, comes), most = Math.sqrt(CRAWL * CRAWL + 2 * brakes * Math.max(0, left));
                double goes = Math.max(0, -turning * omega) - (alongX * vx + alongY * vy);
                if (goes <= most) continue;
                double soon = Math.max(0, inches) / goes, there = robot.heading + omega * soon; // when and how it is beside that, or in front of it
                double past = thing.clearance(robot.x + vx * soon, robot.y + vy * soon, Math.cos(there), Math.sin(there), reach, side);
                double free = Math.max(0, Math.min(1, (past - ROOM) / PASSES));
                slowDown(alongX, alongY, turning, most + free * (goes - most));
            }
        }
    }

    /** @param alongX how much farther away the thing gets for each inch along x, and so on */
    private void slowDown(double alongX, double alongY, double turning, double most) {
        // If turning takes a corner away from it, that doesn't help for long: the next corner follows.
        double drives = -(alongX * vx + alongY * vy), turns = Math.max(0, -turning * omega), tooFast = drives + turns - most;
        if (tooFast <= 0) return;
        double squared = alongX * alongX + alongY * alongY, less = Math.min(tooFast, Math.max(0, drives));
        if (squared > 1e-6) {
            vx += alongX * less / squared;
            vy += alongY * less / squared;
        }
        if (turns > 0) omega *= Math.max(0, 1 - (tooFast - less) / turns);
    }

    public double vx() {
        return vx;
    }

    public double vy() {
        return vy;
    }

    public double omega() {
        return omega;
    }
}
