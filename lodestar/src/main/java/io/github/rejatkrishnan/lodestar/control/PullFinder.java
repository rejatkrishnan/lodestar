package io.github.rejatkrishnan.lodestar.control;

import java.util.Arrays;

/**
 * Learns where a robot pulls to by itself. Many robots also turn or slide a little when they take off straight ahead, and each time
 * in the same way: one wheel stands on the floor more lightly than the others, the weight is on one side, or one motor is stronger.
 * Whoever knows that can steer against it in the same moment, and not only once the robot has turned.
 *
 * <p>What a push in one direction does to the others is described by eight numbers. This follows the robot with one filter for each
 * direction, and whenever the robot does something else than foretold, it works out which of the numbers explain that best.
 */
final class PullFinder {
    /** The directions: ahead, to the left, and turning. Robots pull when they are pushed in one of the first two. */
    static final int AHEAD = 0, LEFT = 1, TURN = 2;

    /**
     * What makes robots pull, and how much. For each direction: what a push forward, backward, left and right does to it. So a
     * robot that learned from driving ahead also knows what comes when it drives to the side.
     */
    private static final double[][][] CAUSES = {
        {{0, 0, 0.2, 0.2}, {0, 0, 0.05, -0.05}},
        {{0.2, 0.2, 0, 0}, {0.05, -0.05, 0, 0}},
        {
            {0.15, -0.15, -0.15, 0.15}, // two wheels carry less weight, see DriveModel.twist()
            {0.1, 0.1, 0, 0}, // the weight is on one side, or the motors there are weaker
            {0, 0, 0.1, 0.1}, // the same in front or behind
            {0.025, -0.025, 0.025, -0.025} // anything else
        }};

    /** Once Auto Tune has measured the pulls, they are only this share of that off. After so many seconds they may have changed. */
    private static final double KNOWN = 0.25, CHANGES = 400;

    /** Robots pull because a wheel slips. With less than this share of the hardest push, none does. */
    private static final double HOLDS = 0.2;

    /**
     * It only learns while the robot really speeds up or brakes. A robot that pushes against a wall does not turn, however it
     * stands on its wheels. In the last so many seconds its speed should have changed by at least so many in/s, and by at least
     * this share of what the motors should do.
     */
    private static final double LATELY = 0.1, CLEAR = 4, FREE = 0.5;

    /** No robot pulls harder than this. Something else is wrong then. */
    static final double MOST = 0.4;

    /** See {@link DriveModel#pulls}. */
    private final double[][] pulls;

    private final double[] volts, most; // for each unit of acceleration: kA; and the hardest pushes ahead and to the left
    private final AxisFilter[] filters = {new AxisFilter(1, 2000), new AxisFilter(1, 2000), new AxisFilter(0.1, 2000)};

    /** For each direction: what each pull would have changed in the filter by now, and how unsure the pulls are, at first and now. */
    private final double[][][] traces = new double[3][4][4], likely = new double[3][4][4], unsure = new double[3][4][4];

    private final double[] seen = new double[4], shares = new double[4], pushes = new double[4];

    private double shouldX, shouldY, didX, didY, lastX, lastY; // how the speed should have changed lately, and how it did

    PullFinder(DriveModel model) {
        pulls = model.pulls();
        volts = new double[] {model.kAx, model.kAy, model.kAw};
        most = new double[] {model.maxAccelX, model.maxAccelY};
        for (int axis = 0; axis < 3; axis++) {
            boolean known = false;
            for (double pull : pulls[axis]) known |= pull != 0;
            for (int i = 0; i < 4; i++) {
                for (int k = 0; k < 4; k++) {
                    for (double[] cause : CAUSES[axis]) likely[axis][i][k] += cause[i] * cause[k];
                    unsure[axis][i][k] = (known ? KNOWN * KNOWN : 1) * likely[axis][i][k];
                }
            }
        }
    }

    void reset(double vx, double vy, double w) {
        filters[AHEAD].reset(vx);
        filters[LEFT].reset(vy);
        filters[TURN].reset(w);
        for (double[][] trace : traces) for (double[] row : trace) Arrays.fill(row, 0);
        shouldX = shouldY = didX = didY = 0;
        lastX = vx;
        lastY = vy;
    }

    /** What it has learned so far, see {@link DriveModel#pulls}. */
    double[][] pulls() {
        return pulls;
    }

    /**
     * How much the robot speeds up in one direction for each unit that it is pushed to speed up in another one.
     *
     * @param push the acceleration in that other direction, for its sign
     */
    double pull(int axis, int along, double push) {
        return pulls[axis][2 * along + (push > 0 ? 0 : 1)] * slips(along, push) * volts[along] / volts[axis];
    }

    /** How much of a pull comes with this push: nothing with a gentle one, and all of it with the hardest. */
    private double slips(int along, double push) {
        return Math.max(0, 1 - HOLDS * most[along] / Math.max(1, Math.abs(push))) / (1 - HOLDS);
    }

    /** Adds the pulls to what the motors do by themselves. */
    void addTo(double[] accel) {
        double x = accel[AHEAD], y = accel[LEFT];
        accel[AHEAD] += pull(AHEAD, LEFT, y) * y;
        accel[LEFT] += pull(LEFT, AHEAD, x) * x;
        accel[TURN] += pull(TURN, AHEAD, x) * x + pull(TURN, LEFT, y) * y;
    }

    /**
     * Takes in a reading.
     *
     * @param accel what the motors do to the robot by themselves
     * @param c cosine and
     * @param s sine of how far the robot turned the other way since the last reading
     * @param rocksX how often the robot rocks per second when it drives ahead, and {@code rocksY} to the side
     * @param learns false if something else moves the robot now
     */
    void listen(double vx, double vy, double w, double[] accel, double c, double s, double dt, double rocksX, double rocksY,
            boolean learns) {
        AxisFilter ahead = filters[AHEAD], left = filters[LEFT], turn = filters[TURN];
        double turned = ahead.speed * c - left.speed * s;
        left.speed = ahead.speed * s + left.speed * c;
        ahead.speed = turned;
        ahead.rocks = rocksX;
        left.rocks = rocksY;
        double x = accel[AHEAD], y = accel[LEFT];
        double alongX = x * slips(AHEAD, x) * volts[AHEAD], alongY = y * slips(LEFT, y) * volts[LEFT];
        pushes[0] = Math.max(0, alongX);
        pushes[1] = Math.min(0, alongX);
        pushes[2] = Math.max(0, alongY);
        pushes[3] = Math.min(0, alongY);
        ahead.update(vx, x + pull(AHEAD, LEFT, y) * y, dt);
        left.update(vy, y + pull(LEFT, AHEAD, x) * x, dt);
        turn.update(w, accel[TURN] + pull(TURN, AHEAD, x) * x + pull(TURN, LEFT, y) * y, dt);
        learns &= speedsUp(vx, vy, x, y, c, s, dt);
        for (int axis = 0; axis < 3; axis++) learn(axis, dt, learns);
    }

    /** Whether the robot really gets faster or slower, as its motors want it to. */
    private boolean speedsUp(double vx, double vy, double x, double y, double c, double s, double dt) {
        double keep = Math.exp(-dt / LATELY), should = shouldX, did = didX;
        shouldX = keep * (should * c - shouldY * s) + x * dt;
        shouldY = keep * (should * s + shouldY * c) + y * dt;
        didX = keep * (did * c - didY * s) + vx - (lastX * c - lastY * s);
        didY = keep * (did * s + didY * c) + vy - (lastX * s + lastY * c);
        lastX = vx;
        lastY = vy;
        double size = shouldX * shouldX + shouldY * shouldY;
        return size > CLEAR * CLEAR && didX * shouldX + didY * shouldY > FREE * size;
    }

    /** One step of a Kalman filter for the pulls in one direction, on top of the filter for its speed. */
    private void learn(int axis, double dt, boolean learns) {
        AxisFilter filter = filters[axis];
        double[][] trace = traces[axis], unsure = this.unsure[axis], likely = this.likely[axis];
        for (int k = 0; k < 4; k++) {
            seen[k] = k / 2 == axis ? 0 : filter.trace(trace, k, pushes[k] / volts[axis], dt);
        }
        if (!learns || filter.hit) return;
        double usual = filter.usual;
        for (int i = 0; i < 4; i++) {
            shares[i] = 0;
            for (int k = 0; k < 4; k++) shares[i] += unsure[i][k] * seen[k];
            usual += seen[i] * shares[i];
        }
        for (int i = 0; i < 4; i++) {
            if (i / 2 == axis) continue;
            double was = pulls[axis][i];
            pulls[axis][i] = Math.max(-MOST, Math.min(MOST, was + shares[i] / usual * filter.off));
            filter.follow(trace, i, pulls[axis][i] - was);
            for (int k = 0; k < 4; k++) {
                unsure[i][k] -= shares[i] * shares[k] / usual;
                unsure[i][k] += (likely[i][k] - unsure[i][k]) * dt / CHANGES;
            }
        }
    }
}
