package io.github.rejatkrishnan.lodestar.control;

import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.path.PathSample;

/**
 * About how long a robot with plain wheels needs for a way. That takes much less time than to plan it with {@link SpeedPlan}, and is good enough to
 * choose between several ways.
 */
public final class QuickTimes {
    /** It works out ahead of time how fast the robot may go in bends of so many radians per inch. */
    private static final double[] BENDS = {0, 0.01, 0.02, 0.035, 0.055, 0.08, 0.11, 0.15, 0.2, 0.3, 0.5};

    /** And how hard it can speed up and brake at so many parts of its top speed. */
    private static final int SPEEDS = 8;

    /** This is a bend that begins quickly, in radians per square inch. */
    private static final double BEGINS = 0.02;

    /** When it is faster than planned by less than so many inches per second, it still gets slow enough in time. */
    private static final double TOO_FAST = 5;

    /** Each inch per second that it is too fast counts like so many seconds. */
    public static final double PENALTY = 1;

    /** It ends each part of its way gently: with so many inches per second squared. */
    private static final double ENDS = 12;

    /** Near its limit in a bend, this share of its strength is still left for speeding up and braking. */
    private static final double LEFT = 0.1;

    private final DriveModel model;
    private final double volts, top, turns, settles;
    private final double[] fastest = new double[BENDS.length], speedUp = new double[SPEEDS + 1], brake = new double[SPEEDS + 1];
    private double[] v = new double[0], most = v;

    /** @param volts what the battery gives */
    public QuickTimes(DriveModel model, Tuning tuning, double volts) {
        this.model = model;
        this.volts = PathFollower.planningVolts(volts);
        settles = tuning.stoppingGain();
        WheelSolver solver = new WheelSolver(model, -1);
        solver.limitPush(SpeedPlan.SPARE * tuning.hardestPush());
        double high = model.topSpeedForward(volts);
        for (int k = 0; k < BENDS.length; k++) {
            fastest[k] = Math.max(1, highest(solver, tuning, BENDS[k], 0, k == 0 ? high : fastest[k - 1]));
        }
        top = fastest[0];
        double at = highest(solver, tuning, 0, BEGINS, top);
        turns = at * at * BEGINS;
        solver.limitPush(tuning.hardestPush());
        for (int k = 0; k <= SPEEDS; k++) {
            load(solver, top * k / SPEEDS, 0, 0);
            speedUp[k] = solver.range(this.volts, SpeedPlan.LAUNCH, tuning.grip) ? Math.max(0, solver.hi) : 0;
            load(solver, top * k / SPEEDS, 0, 0);
            brake[k] = solver.range(this.volts, WheelSolver.BRAKES * tuning.grip, WheelSolver.BRAKES * tuning.grip) ? Math.max(5, -solver.lo) : 5;
        }
    }

    /** Whether these numbers are for another robot, or for another battery. */
    public boolean isFor(DriveModel its, double itsVolts) {
        return its == model && Math.abs(PathFollower.planningVolts(itsVolts) - volts) < 0.2;
    }

    private static void load(WheelSolver solver, double v, double bends, double begins) {
        solver.loadThere(v, 0, bends * v, v, 0, bends * v, 0, bends * v * v, begins * v * v, 1, 0, bends, 0, 0, 0);
    }

    private double highest(WheelSolver solver, Tuning tuning, double bends, double begins, double high) {
        double does = 0, fails = high;
        load(solver, high, bends, begins);
        if (solver.goesOn(volts, tuning.grip)) return high;
        for (int i = 0; i < 8; i++) {
            double v = (does + fails) / 2;
            load(solver, v, bends, begins);
            if (solver.goesOn(volts, tuning.grip)) does = v;
            else fails = v;
        }
        return does;
    }

    private double inBend(double bends) {
        int k = 1;
        while (k + 1 < BENDS.length && BENDS[k] < bends) k++;
        double share = Math.min(1, (bends - BENDS[k - 1]) / (BENDS[k] - BENDS[k - 1]));
        return fastest[k - 1] + share * (fastest[k] - fastest[k - 1]);
    }

    private double at(double[] table, double speed) {
        double u = Math.min(SPEEDS, speed / top * SPEEDS);
        int k = Math.min(SPEEDS - 1, (int) u);
        return table[k] + (u - k) * (table[k + 1] - table[k]);
    }

    /** What is left of its strength at a speed in a bend where it may go no faster than that. */
    private static double left(double v, double most) {
        double share = v / most, used = share * share;
        return Math.sqrt(Math.max(LEFT, 1 - used * used));
    }

    /** So many inches the robot needs to stop when it is so fast. */
    public double inchesToStop(double speed) {
        double inches = 0, v = 0;
        while (true) { // inch by inch back from where it stands, as seconds(...) does it
            double push = Math.min(at(brake, v), settles * v + ENDS), before = v * v + 2 * push;
            if (before >= speed * speed) return inches + (speed * speed - v * v) / (2 * push);
            v = Math.sqrt(before);
            inches++;
        }
    }

    /**
     * How long a way takes until the robot stops at its end, in seconds, or many more if it is too fast for that.
     *
     * @param s how many inches each point of the way is from its start, and {@code headings} how the robot faces there
     * @param begins how fast the robot is at the start, in inches per second
     * @param limit the most inches per second
     */
    public double seconds(double[] s, double[] headings, double begins, double limit) {
        int n = s.length;
        if (v.length < n) {
            v = new double[n];
            most = new double[n];
        }
        v[n - 1] = 0;
        for (int i = n - 2; i > 0; i--) { // it has to brake in time
            double before = Math.max(1e-6, s[i] - s[i - 1]), after = Math.max(1e-6, s[i + 1] - s[i]);
            double ahead = (headings[i + 1] - headings[i]) / after, back = (headings[i] - headings[i - 1]) / before;
            double bendsMore = Math.abs(ahead - back) / ((before + after) / 2);
            most[i] = Math.min(limit, inBend(Math.abs(ahead + back) / 2));
            if (bendsMore * most[i] * most[i] > turns) most[i] = Math.sqrt(turns / bendsMore);
            double next = v[i + 1], push = Math.min(at(brake, next) * left(next, i + 2 == n ? top : most[i + 1]), settles * next + ENDS);
            double v2 = next * next + 2 * push * after;
            v[i] = v2 < most[i] * most[i] ? Math.sqrt(v2) : most[i];
        }
        double tooFast = begins - TOO_FAST - Math.sqrt(v[1] * v[1] + 2 * at(brake, v[1]) * (s[1] - s[0])), now = Math.max(3, begins);
        double seconds = tooFast > 0 ? PENALTY * tooFast : 0;
        for (int i = 1; i < n; i++) { // and it takes a while to get fast
            double inches = s[i] - s[i - 1], push = at(speedUp, now) * left(now, i == 1 ? top : most[i - 1]), v2 = now * now + 2 * push * inches;
            double next = Math.max(3, v2 < v[i] * v[i] ? Math.sqrt(v2) : v[i]);
            seconds += 2 * inches / (now + next);
            now = next;
        }
        return seconds;
    }

    /** Whether a robot that already goes so many inches per second is too fast for the bends at the start of a way. */
    public boolean isTooFast(Path way, double begins) {
        int n = way.size();
        double[] s = new double[n], headings = new double[n];
        PathSample at = new PathSample();
        for (int i = 0; i < n; i++) {
            way.sample(s[i] = i * way.step(), at);
            headings[i] = at.heading;
        }
        return isTooFast(s, headings, begins);
    }

    /** The same for a way like the one for {@link #seconds}. */
    public boolean isTooFast(double[] s, double[] headings, double begins) {
        return seconds(s, headings, begins, Double.POSITIVE_INFINITY) > seconds(s, headings, 0, Double.POSITIVE_INFINITY);
    }

    /** To turn on the spot, in seconds. */
    public double turnSeconds(double radians) {
        return SpeedPlan.turnSeconds(radians, model, volts, -1);
    }
}
