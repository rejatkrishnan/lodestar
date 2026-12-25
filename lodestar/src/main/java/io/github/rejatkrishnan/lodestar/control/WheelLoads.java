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
     * What is uneven about this robot: {@link DriveModel#twist}, {@link DriveModel#weightAhead} and {@link DriveModel#weightLeft}.
     * The robot learns more about it while it drives.
     */
    final double[] uneven;

    /** How much grip this floor has, compared with the one where the robot was tuned. */
    double floor = 1;

    /** The wheel whose motor does nothing, or -1 as long as all four work, see {@link MotorFinder}. */
    int dead = -1;

    private final DriveModel model;
    private final double holdsAhead, holdsLeft; // volts
    private final double lags;
    private final double[] can = new double[4];

    WheelLoads(DriveModel model) {
        this.model = model;
        uneven = new double[] {model.twist, model.weightAhead, model.weightLeft};
        holdsAhead = EVEN * model.holds * model.kAx * model.maxAccelX;
        holdsLeft = EVEN * model.holds * (model.kAy * model.maxAccelY + model.rollers);
        lags = model.kAx / (2 * model.kAw);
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
     * @param leanX how far the robot leans back, and {@code leanY} to the right
     */
    void carry(double leanX, double leanY, double[] uneven, double[] out) {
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
        double left = Math.abs(nets[1] + nets[2] - nets[0] - nets[3]) + 1e-9;
        double holds = floor * (ahead + left) / (ahead / holdsAhead + left / holdsLeft);
        carry(leanX, leanY, uneven, out);
        for (int i = 0; i < 4; i++) out[i] *= holds * (1 + (BRAKES - 1) * brakes(push, i));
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
        for (int i = 0; i < 4; i++) {
            double does = push.nets[i] * WheelSolver.arrives(push.nets[i] / can[i], brakes(push, i));
            x += does;
            y += WheelSolver.SY[i] * does;
            w += WheelSolver.SW[i] * does;
        }
        double ahead = x / 4 / model.kAx, left = y / 4 / model.kAy;
        out[0] = ahead;
        out[1] = left - push.dragY;
        out[2] = w / 4 / model.kAw - push.dragW + lags(ahead, left, uneven);
    }

    /**
     * How quickly the robot begins to turn left by itself when its wheels push it this hard ahead and to the left. Weight that sits off
     * the middle of the wheels lags behind.
     */
    double lags(double ahead, double left, double[] uneven) {
        return lags * (uneven[LEFT] * ahead - uneven[AHEAD] * left);
    }
}
