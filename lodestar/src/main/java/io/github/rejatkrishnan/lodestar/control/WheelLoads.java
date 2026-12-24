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
    private static final double BRAKES = 2.5, TURNS = 0.6;

    /** What a wheel still carries when the robot has all but tipped over it. */
    private static final double LEAST = 0.05;

    /**
     * What is uneven about this robot: {@link DriveModel#twist}, {@link DriveModel#weightAhead} and {@link DriveModel#weightLeft}.
     * The robot learns more about it while it drives.
     */
    final double[] uneven;

    /** How much grip this floor has, compared with the one where the robot was tuned. */
    double floor = 1;

    private final DriveModel model;
    private final double holdsAhead, holdsLeft; // volts
    private final double lags;
    private final double[] carries = new double[4];

    WheelLoads(DriveModel model) {
        this.model = model;
        uneven = new double[] {model.twist, model.weightAhead, model.weightLeft};
        holdsAhead = EVEN * model.holds * model.kAx * model.maxAccelX;
        holdsLeft = EVEN * model.holds * model.kAy * model.maxAccelY;
        lags = model.kAx / (2 * model.kAw);
    }

    /** What the motors do to the wheels at one moment. */
    static final class Push {
        /** The volts that push each wheel, and the volts that each makes because it turns. */
        final double[] nets = new double[4], turns = new double[4];

        /** How fast the robot would speed up if no wheel ever slipped, and which share of the usual grip that takes. */
        final double[] asked = new double[3];
        double use;

        /** Puts another push in place of so large a share of this one. */
        void mix(Push other, double share) {
            for (int i = 0; i < 4; i++) {
                nets[i] += share * (other.nets[i] - nets[i]);
                turns[i] += share * (other.turns[i] - turns[i]);
            }
            for (int i = 0; i < 3; i++) asked[i] += share * (other.asked[i] - asked[i]);
            use += share * (other.use - use);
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

    /**
     * What a push does to the robot.
     *
     * @param out how fast it speeds up: ahead, to the left, and turning left
     * @return the share of the push that arrives
     */
    double act(Push push, double leanX, double leanY, double[] uneven, double[] out) {
        double[] nets = push.nets;
        double ahead = Math.abs(nets[0] + nets[1] + nets[2] + nets[3]) + 1e-9;
        double left = Math.abs(nets[1] + nets[2] - nets[0] - nets[3]) + 1e-9;
        double holds = floor * (ahead + left) / (ahead / holdsAhead + left / holdsLeft);
        carry(leanX, leanY, uneven, carries);
        double x = 0, y = 0, w = 0, all = 1e-9, arrived = 1e-9;
        for (int i = 0; i < 4; i++) {
            double net = nets[i], turns = push.turns[i];
            double brakes = net * turns < 0 ? 1 + (BRAKES - 1) * Math.min(1, Math.abs(turns) / TURNS) : 1;
            double does = net * WheelSolver.arrives(net / (holds * brakes * carries[i]));
            x += does;
            y += WheelSolver.SY[i] * does;
            w += WheelSolver.SW[i] * does;
            all += net * net;
            arrived += net * does;
        }
        out[0] = x / 4 / model.kAx;
        out[1] = y / 4 / model.kAy;
        // Weight that sits off the middle of the wheels lags behind, and that turns the robot.
        out[2] = w / 4 / model.kAw + lags * (uneven[LEFT] * out[0] - uneven[AHEAD] * out[1]);
        return arrived / all;
    }
}
