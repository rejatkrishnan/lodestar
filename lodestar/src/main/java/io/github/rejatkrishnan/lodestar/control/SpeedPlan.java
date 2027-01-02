package io.github.rejatkrishnan.lodestar.control;

import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.path.PathSample;

/**
 * The fastest speed the robot may have at each point of a path and still make every turn and the stop
 * at the end.
 *
 * <p>This is the braking half of a time-optimal profile. It comes from the wheel limits themselves:
 * voltage, tire grip, how sharply the path bends and how fast the robot has to rotate. The follower
 * then drives flat out until it meets this curve. Because the curve depends on position and not on
 * time, a robot that gets bumped or held up simply carries on.
 */
public final class SpeedPlan {
    private final double[] limit;
    private final double step;
    private final double length;

    /** How much of the measured grip to use for speeding up, where slipping a little does no harm. */
    static final double LAUNCH = 1.25;

    /** How much of the hardest allowed push to plan with. The rest is kept for corrections. */
    static final double SPARE = 0.7;

    /** With a dead motor, a turn takes about so many times as long. */
    private static final double SLOWER = 1.5;

    /** The highest speed at each point is found to within the robot's top speed divided by this. */
    private static final int PARTS = 4096;

    private SpeedPlan(double[] limit, double step, double length) {
        this.limit = limit;
        this.step = step;
        this.length = length;
    }

    /**
     * @param grip fraction of the tire grip to plan with; the rest is kept for corrections
     * @param most the hardest push the robot may get, in in/s^2
     * @param settle how quickly the last inch is closed, in 1/seconds
     * @param dead the wheel whose motor does nothing, or -1
     */
    public static SpeedPlan compute(
            Path path, DriveModel model, double volts, double grip, double most, double settle, int dead) {
        int n = path.size();
        double step = path.step();
        double[] v = new double[n];
        WheelSolver solver = new WheelSolver(model, dead);
        solver.limitPush(SPARE * most * path.grip());
        solver.gentle = path.grip();
        Point point = new Point();
        double fastest = Math.max(model.topSpeedForward(volts), model.topSpeedStrafe(volts)) * 1.05;

        for (int i = 0; i < n; i++) {
            point.read(path, i);
            double high = Math.min(fastest, path.speedLimitAt(i));
            // It mostly goes on changing as it did between the last two points.
            double guess = i < 2 ? high : 2 * v[i - 1] - v[i - 2];
            v[i] = Math.max(highest(solver, point, high, guess, volts, grip), 1.0);
        }
        if (path.stopsAtEnd()) v[n - 1] = 0;

        for (int i = n - 2; i >= 0; i--) {
            double next = v[i + 1];
            if (v[i] <= next) continue; // it doesn't have to brake here
            point.read(path, i);
            double guess = next;
            for (int k = 0; k < 2; k++) {
                double speed = (next + guess) / 2;
                double brake = braking(solver, point, speed, volts, grip);
                brake = Math.min(brake, settle * speed + 12);
                guess = Math.sqrt(next * next + 2 * brake * step);
            }
            v[i] = Math.min(v[i], guess);
        }
        return new SpeedPlan(v, step, path.length());
    }

    /**
     * The highest speed that the wheels can do at a point.
     *
     * @param high the highest one that counts
     * @param guess about what it should be. The better this is, the sooner it is found
     */
    static double highest(WheelSolver solver, Point point, double high, double guess, double volts, double grip) {
        int does = 0, fails = PARTS + 1, step = 1, tries = (int) Math.max(1, Math.min(PARTS, PARTS * guess / high));
        while (fails - does > 1) {
            if (possible(solver, point, high * tries / PARTS, volts, grip)) does = tries;
            else fails = tries;
            // It goes on in steps that get longer and longer until one goes too far. Then it halves what is left.
            if (fails > PARTS) tries = Math.min(PARTS, does + step);
            else if (does == 0) tries = Math.max(1, fails - step);
            else tries = (does + fails) / 2;
            step *= 4;
        }
        return high * does / PARTS;
    }

    static boolean possible(WheelSolver solver, Point point, double v, double volts, double grip) {
        point.load(solver, v);
        return solver.goesOn(volts, grip);
    }

    private static double braking(WheelSolver solver, Point point, double v, double volts, double grip) {
        point.load(solver, v);
        if (solver.plain()) grip *= WheelSolver.BRAKES;
        if (!solver.range(volts, grip, grip)) return 5;
        return Math.max(5, -solver.lo);
    }

    /** What the robot does at one stored point of a path. */
    static final class Point {
        final PathSample p = new PathSample();
        double ux, uy; // which way it goes, as the robot sees it

        void read(Path path, int i) {
            path.sample(i * path.step(), p);
            double c = Math.cos(p.heading), s = Math.sin(p.heading);
            ux = p.tx * c + p.ty * s;
            uy = -p.tx * s + p.ty * c;
        }

        /** Tells the solver what the wheels have to do there at a speed. */
        void load(WheelSolver solver, double v) {
            double across = p.curvature * v * v;
            solver.load(ux * v, uy * v, p.headingRate * v,
                    ux * v, uy * v, p.headingRate * v,
                    -uy * across, ux * across, p.headingAccel * v * v,
                    ux, uy, p.headingRate,
                    0, 0, 0);
        }
    }

    /** A plan for an amount of grip between two others. Speed squared grows evenly with grip. */
    static SpeedPlan between(SpeedPlan less, SpeedPlan more, double share) {
        double[] v = new double[less.limit.length];
        for (int i = 0; i < v.length; i++) {
            double a = less.limit[i] * less.limit[i], b = more.limit[i] * more.limit[i];
            v[i] = Math.sqrt(a + (b - a) * share);
        }
        return new SpeedPlan(v, less.step, less.length);
    }

    /** Speed limit in inches per second at a distance along the path. */
    public double at(double s) {
        double u = Math.max(0, Math.min(length, s)) / step;
        int i = Math.min((int) u, limit.length - 2);
        // Speed squared is what changes evenly with distance under steady braking.
        double a = limit[i] * limit[i], b = limit[i + 1] * limit[i + 1];
        return Math.sqrt(a + (b - a) * (u - i));
    }

    /** Estimated time to drive the whole path from a standstill, in seconds. */
    public static double estimateSeconds(
            Path path, SpeedPlan plan, DriveModel model, double volts, double grip, double most, int dead) {
        double[] times = times(path, plan, model, volts, grip, most, dead);
        return times[times.length - 1];
    }

    /** Estimated time to turn on the spot, in seconds. */
    static double turnSeconds(double radians, DriveModel model, double volts, int dead) {
        return (dead < 0 ? 1 : SLOWER) * turnSeconds(radians, 0.85 * model.maxAccelW, 0.9 * model.topSpeedTurn(volts));
    }

    private static double turnSeconds(double radians, double accel, double fastest) {
        double turn = Math.abs(radians);
        return turn < fastest * fastest / accel ? 2 * Math.sqrt(turn / accel) : turn / fastest + fastest / accel;
    }

    /** When the robot gets to each stored point of the path, in seconds after it starts from a standstill. */
    static double[] times(Path path, SpeedPlan plan, DriveModel model, double volts, double grip, double most, int dead) {
        WheelSolver solver = new WheelSolver(model, dead);
        solver.limitPush(most);
        Point point = new Point();
        double[] times = new double[path.size()];
        double v = 3, step = path.step(), turned = 0;
        for (int i = 0; i + 1 < times.length; i++) {
            point.read(path, i);
            if (i == 0) turned = point.p.heading;
            point.load(solver, v);
            // In a bend or a turn, the battery may not have the volts for this speed. Then the robot gets slower by itself.
            double accel = solver.range(volts, LAUNCH, grip * path.grip()) ? solver.hi : 0;
            if (path.grip() < 1) accel = Math.min(accel, path.grip() * solver.launch());
            double fastest = Math.sqrt(Math.max(3 * 3, v * v + 2 * accel * step));
            double next = Math.min(fastest, Math.max(3, plan.at((i + 1) * step)));
            times[i + 1] = times[i] + 2 * step / (v + next);
            v = next;
        }
        // A short move with a big turn takes as long as the turn.
        path.sample(path.length(), point.p);
        double turns = turnSeconds(point.p.heading - turned, 0.6 * model.maxAccelW, 0.8 * model.topSpeedTurn(volts));
        double longer = (dead < 0 ? 1 : SLOWER) * turns / times[times.length - 1];
        if (longer > 1) for (int i = 0; i < times.length; i++) times[i] *= longer;
        return times;
    }
}
