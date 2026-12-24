package io.github.rejatkrishnan.lodestar.control;

import java.util.Arrays;

/**
 * Learns how the robot's weight stands on its wheels, from what the robot does by itself when it takes off.
 *
 * <p>Many robots turn or slide a little whenever they take off, and each time in the same way. Whoever knows why can steer against it
 * in the same moment, and not only once the robot has turned. All of it comes from three numbers, see {@link WheelLoads#uneven}. So a
 * robot that learned them from driving ahead also knows what comes when it drives to the side.
 *
 * <p>This follows the robot with one filter for each direction. Whenever the robot does something else than foretold, it works out
 * which of the three numbers explain that best.
 */
final class LoadFinder {
    /** How uneven robots are as a rule: the twist, and how far their weight sits ahead or to the left. */
    private static final double[] LIKELY = {0.2, 0.1, 0.07};

    /** Once Auto Tune has measured these numbers, they are only this share of that off. After so many seconds they may have changed. */
    private static final double KNOWN = 0.3, CHANGES = 400;

    /** No robot stands on its wheels more unevenly than this. Something else is wrong then. */
    static final double MOST = 0.6;

    /**
     * It only learns while the robot really speeds up. A robot that pushes against a wall does not turn, however it stands on its
     * wheels. In the last so many seconds its speed should have changed by at least so many in/s, and by at least this share of what
     * the motors should do.
     */
    private static final double LATELY = 0.1, CLEAR = 4, FREE = 0.5;

    /** To see what a number does, it is changed by this much. */
    private static final double STEP = 0.02;

    private final WheelLoads loads;
    private final AxisFilter[] filters = {filter(1), filter(1), filter(0.1)};

    /** For each direction: what each number would have changed in the filter by now, and in the reading. */
    private final double[][][] traces = new double[3][4][3];
    private final double[][] seen = new double[3][3];

    private final double[][] unsure = new double[3][3];
    private final double[] shares = new double[3], changes = new double[3], tried = new double[3];
    private final double[] accel = new double[3], other = new double[3];

    private double shouldX, shouldY, didX, didY, lastX, lastY; // how the speed should have changed lately, and how it did

    LoadFinder(WheelLoads loads) {
        this.loads = loads;
        boolean known = false;
        for (double number : loads.uneven) known |= number != 0;
        for (int k = 0; k < 3; k++) unsure[k][k] = LIKELY[k] * LIKELY[k] * (known ? KNOWN * KNOWN : 1);
    }

    private static AxisFilter filter(double scale) {
        return new AxisFilter(scale, 8, 2000, 7200, 1.44);
    }

    void reset(double vx, double vy, double w) {
        filters[0].reset(vx);
        filters[1].reset(vy);
        filters[2].reset(w);
        for (double[][] trace : traces) for (double[] row : trace) Arrays.fill(row, 0);
        shouldX = shouldY = didX = didY = 0;
        lastX = vx;
        lastY = vy;
    }

    /**
     * Takes in a reading.
     *
     * @param leanX how far the robot leaned back, and {@code leanY} to the right
     * @param c cosine and
     * @param s sine of how far the robot turned the other way since the last reading
     * @param rocksX how often the robot rocks per second when it drives ahead, and {@code rocksY} to the side
     * @param learns false if something else moves the robot now
     */
    void listen(double vx, double vy, double w, WheelLoads.Push push, double leanX, double leanY, double c, double s, double dt,
            double rocksX, double rocksY, boolean learns) {
        AxisFilter ahead = filters[0], left = filters[1], turn = filters[2];
        double turned = ahead.speed * c - left.speed * s;
        left.speed = ahead.speed * s + left.speed * c;
        ahead.speed = turned;
        ahead.rocks = rocksX;
        left.rocks = rocksY;
        double[] uneven = loads.uneven;
        loads.act(push, leanX, leanY, uneven, accel);
        ahead.update(vx, accel[0], dt);
        left.update(vy, accel[1], dt);
        turn.update(w, accel[2], dt);
        for (int k = 0; k < 3; k++) {
            System.arraycopy(uneven, 0, tried, 0, 3);
            tried[k] += STEP;
            loads.act(push, leanX, leanY, tried, other);
            for (int axis = 0; axis < 3; axis++) {
                seen[axis][k] = filters[axis].trace(traces[axis], k, (other[axis] - accel[axis]) / STEP, dt);
            }
        }
        learns &= speedsUp(vx, vy, accel[0], accel[1], c, s, dt);
        if (!learns || ahead.hit || left.hit || turn.hit) return;
        Arrays.fill(changes, 0);
        for (int axis = 0; axis < 3; axis++) learn(axis);
        for (int i = 0; i < 3; i++) {
            for (int k = 0; k < 3; k++) {
                unsure[i][k] += ((i == k ? LIKELY[i] * LIKELY[i] : 0) - unsure[i][k]) * dt / CHANGES;
            }
        }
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

    /** One step of a Kalman filter for the three numbers, on top of the filter for the speed in one direction. */
    private void learn(int axis) {
        double[] seen = this.seen[axis], uneven = loads.uneven;
        double off = filters[axis].off, usual = filters[axis].usual;
        for (int i = 0; i < 3; i++) {
            shares[i] = 0;
            for (int k = 0; k < 3; k++) shares[i] += unsure[i][k] * seen[k];
            usual += seen[i] * shares[i];
            off -= seen[i] * changes[i]; // what the directions before have already explained
        }
        for (int i = 0; i < 3; i++) {
            double was = uneven[i];
            uneven[i] = Math.max(-MOST, Math.min(MOST, was + shares[i] / usual * off));
            changes[i] += uneven[i] - was;
            for (int k = 0; k < 3; k++) filters[k].follow(traces[k], i, uneven[i] - was);
            for (int k = 0; k < 3; k++) unsure[i][k] -= shares[i] * shares[k] / usual;
        }
    }
}
