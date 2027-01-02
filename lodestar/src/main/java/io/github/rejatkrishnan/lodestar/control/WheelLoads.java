package io.github.rejatkrishnan.lodestar.control;

/**
 * Knows how much of what the motors do arrives at the robot.
 *
 * <p>A wheel can push only as hard as the robot's weight presses it on the floor, and the four wheels rarely carry the same. A robot
 * that takes off leans back, so its front wheels carry less. In a frame that is a little twisted, two wheels carry less than the
 * other two. And the weight may sit off the middle. The wheels that carry less slip first, and then the robot turns or slides to
 * the side by itself.
 */
final class WheelLoads {
    /** Where each number is in {@link #uneven}. */
    static final int TWIST = 0, AHEAD = 1, LEFT = 2;

    /** Which wheels are in front, and which on the left. */
    private static final double[] FRONT = {1, 1, -1, -1}, SIDE = {1, -1, 1, -1};

    /**
     * How much of what the front wheels carry shifts to the back ones for each in/s^2. This suits a robot whose weight sits as high
     * as it is from the middle to the wheels. Most robots are close to that, and it matters little. 386 in/s^2 is how a stone falls.
     */
    private static final double LEANS = 1.0 / 386;

    /** So many seconds it takes until the robot leans. */
    private static final double LEAN_TIME = 0.02;

    /** So many times more than the whole robot, all its wheels would hold if they always carried the same. */
    private static final double EVEN = 1.1;

    /** A wheel that brakes holds so many times better than one that speeds up, once it turns with more than so many volts. */
    private static final double BRAKES = 1.4, TURNS = 0.6;

    /** What a wheel still carries when the robot has all but tipped over it. */
    private static final double LEAST = 0.05;

    /**
     * Four rubber wheels hold a push of at least so many in/s^2 on clean tiles. The encoders of the drive motors can't measure that, so a
     * robot that goes by them drives as if they held much less. But when one of them has to do the work of two, it needs all it can get.
     */
    private static final double RUBBER = 200;

    /** A tire that holds all it can to the side creeps there this fast, in in/s, and by the other number faster for each in/s that it rolls. */
    private static final double CREEPS = 1.5, CREEPS_ALONG = 0.03;

    /** A wheel that spins still holds the robot to the side a little. This is that share of its hold, squared. */
    private static final double SPINS = 0.1;

    /**
     * What is uneven about this robot: {@link DriveModel#twist}, {@link DriveModel#weightAhead} and {@link DriveModel#weightLeft}.
     * The robot learns more about it while it drives.
     */
    final double[] uneven;

    /** How much grip this floor has, compared with the one where the robot was tuned. */
    double floor = 1;

    /** The wheel whose motor does nothing, or -1 as long as all four work, see {@link MotorFinder}. */
    int dead = -1;

    /** How many times as hard as the model says a plain wheel can push that works alone on its side. */
    final double alone;

    private final DriveModel model;
    private final double holdsAhead, holdsLeft; // volts
    private final double lags;
    private final double brakesBetter; // by this share a wheel holds better when it brakes
    private final double[] can = new double[4];

    /**
     * How hard it is to turn a robot with plain wheels around the point where its tires hold it, compared with pushing it: inches squared.
     * And how many times as soon that point slides to the side as the whole robot would.
     */
    private final double around, slides;

    WheelLoads(DriveModel model) {
        this.model = model;
        uneven = new double[] {model.twist, model.weightAhead, model.weightLeft};
        brakesBetter = model.plain ? 0 : BRAKES - 1; // rubber holds alike both ways
        alone = model.plain ? Math.max(1, RUBBER / model.maxAccelX) : 1;
        holdsAhead = EVEN * model.holds * model.kAx * model.maxAccelX;
        holdsLeft = EVEN * model.holds * (model.kAy * model.maxAccelY + model.rollers);
        lags = model.kAx / (2 * model.kAw);
        around = model.kAw * model.kVw / (model.kAx * model.kVx);
        slides = around / Math.max(0.3 * around, around - model.swings * model.swings);
    }

    /** What the motors do to the wheels at one moment. */
    static final class Push {
        /** The volts that push each wheel, and the volts that each makes because it turns. */
        final double[] nets = new double[4], turns = new double[4];

        /** How fast the robot would speed up if no wheel ever slipped, and which share of the usual grip that takes. */
        final double[] asked = new double[3];
        double use;

        /** How much slower it does so because its rollers hold it back, and because it twists its wheels on the floor. */
        double dragY, dragW;

        /** Puts another push in place of so large a share of this one. */
        void mix(Push other, double share) {
            for (int i = 0; i < 4; i++) {
                nets[i] += share * (other.nets[i] - nets[i]);
                turns[i] += share * (other.turns[i] - turns[i]);
            }
            for (int i = 0; i < 3; i++) asked[i] += share * (other.asked[i] - asked[i]);
            use += share * (other.use - use);
            dragY += share * (other.dragY - dragY);
            dragW += share * (other.dragW - dragW);
        }
    }

    /** How far the robot leans when it speeds up like this for a while, as a share of what the wheels on one side carry. */
    static double leans(double accel) {
        return LEANS * accel;
    }

    /** How far it leans a moment later, if it leans this far now. */
    static double leans(double now, double accel, double dt) {
        return now + (LEANS * accel - now) * dt / (dt + LEAN_TIME);
    }

    /**
     * How much of its usual weight each wheel carries.
     *
     * <p>The two plain wheels on a side push together. What one of them carries less, the other one carries more.
     *
     * @param leanX how far the robot leans back, and {@code leanY} to the right
     */
    void carry(double leanX, double leanY, double[] uneven, double[] out) {
        if (model.plain) {
            out[0] = out[2] = Math.max(LEAST, 1 - leanY);
            out[1] = out[3] = Math.max(LEAST, 1 + leanY);
            return;
        }
        double back = leanX - uneven[AHEAD], right = leanY - uneven[LEFT];
        // A twisted frame stands on two wheels more than on the others, until one of those carries nothing at all.
        double twist = Math.max(Math.abs(back - right) - 1, Math.min(1 - Math.abs(back + right), uneven[TWIST]));
        for (int i = 0; i < 4; i++) {
            out[i] = Math.max(LEAST, 1 - FRONT[i] * back - SIDE[i] * right - FRONT[i] * SIDE[i] * twist);
        }
    }

    /** How hard each wheel can push at most, in volts, when the four are asked to do this. */
    void hold(Push push, double leanX, double leanY, double[] uneven, double[] out) {
        double[] nets = push.nets;
        double ahead = Math.abs(nets[0] + nets[1] + nets[2] + nets[3]) + 1e-9;
        double left = (model.plain ? 0 : Math.abs(nets[1] + nets[2] - nets[0] - nets[3])) + 1e-9;
        double holds = floor * (ahead + left) / (ahead / holdsAhead + left / holdsLeft);
        carry(leanX, leanY, uneven, out);
        for (int i = 0; i < 4; i++) out[i] *= holds * (1 + brakesBetter * brakes(push, i));
        if (model.plain && dead >= 0) out[dead ^ 2] *= alone;
    }

    /** 1 for a wheel that brakes and 0 for one that speeds up. In between, it brakes but hardly turns. */
    static double brakes(Push push, int wheel) {
        double turns = push.turns[wheel];
        return push.nets[wheel] * turns < 0 ? Math.min(1, Math.abs(turns) / TURNS) : 0;
    }

    /**
     * What a push does to the robot.
     *
     * @param out how fast it speeds up: ahead, to the left, and turning left
     */
    void act(Push push, double leanX, double leanY, double[] uneven, double[] out) {
        hold(push, leanX, leanY, uneven, can);
        double x = 0, y = 0, w = 0;
        double[] sides = WheelSolver.sides(model);
        for (int i = 0; i < 4; i++) {
            double does = push.nets[i] * WheelSolver.arrives(push.nets[i] / can[i], brakes(push, i));
            x += does;
            y += sides[i] * does;
            w += WheelSolver.SW[i] * does;
        }
        double ahead = x / 4 / model.kAx, left = y / 4 / model.kAy;
        out[0] = ahead;
        out[1] = left - push.dragY;
        if (model.plain) {
            double goes = 0, turns = 0;
            for (int i = 0; i < 4; i++) {
                goes += push.turns[i] / 4 / model.kVx;
                turns += WheelSolver.SW[i] * push.turns[i] / 4 / model.kVw;
            }
            out[0] += model.leads * turns * turns;
            out[1] = 0;
            left = goes * turns; // its tires take it through the bend, and no motor does anything for that
        }
        out[2] = w / 4 / model.kAw - push.dragW + lags(ahead, left, uneven);
    }

    /**
     * What becomes of that on plain wheels when the floor holds too little. The robot turns around a point that is not where its weight
     * is. So when it turns faster or slower, and in each bend, its tires have to push that weight to the side. Where they can't, they slide
     * to the other side, and the robot turns around its weight instead, which is easier to turn.
     *
     * @param vx how fast it drives ahead, {@code vy} how fast it slides to the left at the point that it turns around, and {@code w} how
     *     fast it turns
     * @param out what {@link #act} has found, which this changes
     */
    void slide(Push push, double vx, double vy, double w, double dt, double[] out) {
        if (model.scrapes) return;
        double left = push.nets[0] / can[0], right = push.nets[1] / can[1], used = (Math.min(1, left * left) + Math.min(1, right * right)) / 2;
        double needs = model.swings * out[2] + vx * w, holds = floor * model.maxAccelY * Math.sqrt(Math.max(SPINS, 1 - used));
        // The harder a tire has to hold the robot to the side, the faster it creeps there, until it lets go.
        double soft = CREEPS + CREEPS_ALONG * Math.abs(vx), creeps = (vy - slides * needs * dt) / (soft + slides * holds * dt);
        double misses = holds * Math.max(-1, Math.min(1, -creeps)) - needs;
        out[1] = slides * misses;
        out[2] -= slides * misses * model.swings / around;
    }

    /**
     * How quickly the robot begins to turn left by itself when its wheels push it this hard ahead and to the left. Weight that sits off
     * the middle of the wheels lags behind.
     */
    double lags(double ahead, double left, double[] uneven) {
        return lags * (uneven[LEFT] * ahead - uneven[AHEAD] * left);
    }
}
