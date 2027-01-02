package io.github.rejatkrishnan.lodestar.control;

import java.util.Arrays;

/**
 * Learns how the robot's weight stands on its wheels, and how late its wheels do what they are told, from what the robot does whenever
 * it gets faster or slower.
 *
 * <p>Many robots turn or slide a little whenever they take off, and each time in the same way. Whoever knows why can steer against it
 * in the same moment, and not only once the robot has turned. All of it comes from three numbers, see {@link WheelLoads#uneven}. So a
 * robot that learned them from driving ahead also knows what comes when it drives to the side.
 *
 * <p>The fourth number is a time. A robot has to know what its wheels are about to do before it can tell them anything new. When they
 * react later than it thinks, it corrects the same mistake twice, and so it shakes. Auto Tune measures that. This notices when it is
 * not like that any more.
 *
 * <p>This follows the robot with one filter for each direction. Whenever the robot does something else than foretold, it works out
 * which of the four numbers explain that best. But what something does that hits the robot, or stands in its way, says nothing about
 * them.
 *
 * <p>Two plain wheels on the same side always push together, so it doesn't matter how much each of them carries. With those it only
 * learns how late they are, from driving ahead and back and from turns.
 */
final class LoadFinder {
    /** So many numbers there are, and the last one says how many seconds later than usual the wheels react. */
    static final int ALL = 4;
    private static final int LATE = 3;

    /** How uneven robots are as a rule: the twist, and how far their weight sits ahead or to the left. And how late they are. */
    private static final double[] LIKELY = {0.2, 0.1, 0.07, 0.02};

    /** Once Auto Tune has measured the uneven weight, it is only this share of that off. After so many seconds all may have changed. */
    private static final double KNOWN = 0.3, CHANGES = 400;

    /** No robot stands on its wheels more unevenly than this, and none is so many seconds late. Something else is wrong then. */
    static final double MOST = 0.6, LATEST = 0.08;

    /**
     * It only learns while the robot really speeds up. A robot that pushes against a wall does not turn, however it stands on its
     * wheels. In the last so many seconds its speed should have changed by at least so many in/s, and by at least this share of what
     * the motors should do.
     */
    private static final double LATELY = 0.1, CLEAR = 4, FREE = 0.5;

    /** And it may not go more than so many in/s elsewhere than its motors want it to. Else it slides along something that is in its way. */
    private static final double ELSEWHERE = 4;

    /** The same as {@link #CLEAR} for a turn, in rad/s. */
    private static final double CLEAR_TURN = 0.4;

    /** What counts as much as one in/s when the robot turns, in rad/s. Turns on plain wheels are less exact, because their tires slide. */
    private static final double TURN = 0.1, TURN_IF_PLAIN = 0.2;

    /** To see what a number does, it is changed by this much. The one in seconds is changed by the second. */
    static final double STEP = 0.02, SHIFT = 0.008;

    private final WheelLoads loads;
    private final boolean plain;
    private final AxisFilter[] filters;

    /** For each direction: what each number would have changed in the filter by now, and in the reading. */
    private final double[][][] traces = new double[3][4][ALL];
    private final double[][] seen = new double[3][ALL];

    private final double[][] unsure = new double[ALL][ALL];
    private final double[] shares = new double[ALL], changes = new double[ALL], tried = new double[3];
    private final double[] accel = new double[3], other = new double[3];
    private double late;

    private double shouldX, shouldY, didX, didY, lastX, lastY; // how the speed should have changed lately, and how it did
    private double shouldTurn, didTurn, lastTurn;

    /** @param plain true if the robot has plain wheels */
    LoadFinder(WheelLoads loads, boolean plain) {
        this.loads = loads;
        this.plain = plain;
        filters = new AxisFilter[] {filter(1), filter(1), filter(plain ? TURN_IF_PLAIN : TURN)};
        boolean known = false;
        for (double number : loads.uneven) known |= number != 0;
        for (int k = plain ? LATE : 0; k < ALL; k++) unsure[k][k] = LIKELY[k] * LIKELY[k] * (known && k != LATE ? KNOWN * KNOWN : 1);
    }

    /** How many seconds later than usual the wheels do what they are told. */
    double late() {
        return late;
    }

    private static AxisFilter filter(double scale) {
        return new AxisFilter(scale, 400, 8, 2000, 7200, 1.44);
    }

    void reset(double vx, double vy, double w) {
        filters[0].reset(vx);
        filters[1].reset(vy);
        filters[2].reset(w);
        for (double[][] trace : traces) for (double[] row : trace) Arrays.fill(row, 0);
        shouldX = shouldY = shouldTurn = didX = didY = didTurn = 0;
        lastX = vx;
        lastY = vy;
        lastTurn = w;
    }

    /** Keeps in mind what it knows now, because what it learns from here on may be wrong. */
    void remember(Memory memory) {
        System.arraycopy(loads.uneven, 0, memory.uneven, 0, 3);
        for (int i = 0; i < ALL; i++) System.arraycopy(unsure[i], 0, memory.unsure[i], 0, ALL);
        memory.late = late;
    }

    /** Forgets what it has learned since then. */
    void goBackTo(Memory memory) {
        System.arraycopy(memory.uneven, 0, loads.uneven, 0, 3);
        for (int i = 0; i < ALL; i++) System.arraycopy(memory.unsure[i], 0, unsure[i], 0, ALL);
        late = memory.late;
    }

    /**
     * Takes in a reading.
     *
     * @param push what the motors did to the wheels since the last one, and {@code earlier} the same {@link #SHIFT} seconds before that
     * @param leanX how far the robot leaned back, and {@code leanY} to the right
     * @param c cosine and
     * @param s sine of how far the robot turned the other way since the last reading
     * @param rocksX how often the robot rocks per second when it drives ahead, and {@code rocksY} to the side
     * @param blurs how far off this reading may be in each direction, because nobody knows exactly when it was taken
     * @param learns false if something else moves the robot now
     */
    void listen(double vx, double vy, double w, WheelLoads.Push push, WheelLoads.Push earlier, double leanX, double leanY,
            double c, double s, double dt, double rocksX, double rocksY, double[] blurs, boolean learns) {
        AxisFilter ahead = filters[0], left = filters[1], turn = filters[2];
        double turned = ahead.speed * c - left.speed * s;
        left.speed = ahead.speed * s + left.speed * c;
        ahead.speed = turned;
        ahead.rocks = rocksX;
        left.rocks = rocksY;
        for (int axis = 0; axis < 3; axis++) filters[axis].blur = blurs[axis];
        double[] uneven = loads.uneven;
        loads.act(push, leanX, leanY, uneven, accel);
        ahead.update(vx, accel[0], dt);
        left.update(vy, accel[1], dt);
        turn.update(w, accel[2], dt);
        for (int k = plain ? LATE : 0; k < ALL; k++) {
            System.arraycopy(uneven, 0, tried, 0, 3);
            if (k != LATE) tried[k] += STEP;
            loads.act(k == LATE ? earlier : push, leanX, leanY, tried, other);
            for (int axis = 0; axis < 3; axis++) {
                seen[axis][k] = filters[axis].trace(traces[axis], k, (other[axis] - accel[axis]) / (k == LATE ? SHIFT : STEP), dt);
            }
        }
        boolean faster = speedsUp(vx, vy, accel[0], accel[1], c, s, dt), quicker = turnsQuicker(w, accel[2], dt);
        learns &= faster || plain && quicker;
        if (!learns || ahead.hit || left.hit || turn.hit) return;
        Arrays.fill(changes, 0);
        for (int axis = 0; axis < 3; axis += plain ? 2 : 1) learn(axis); // plain wheels do nothing to the side
        for (int i = plain ? LATE : 0; i < ALL; i++) {
            for (int k = 0; k < ALL; k++) {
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
        return size > CLEAR * CLEAR && didX * shouldX + didY * shouldY > FREE * size
                && Math.abs(didX * shouldY - didY * shouldX) < ELSEWHERE * Math.sqrt(size);
    }

    /** Whether the robot really turns faster or slower, as its motors want it to. */
    private boolean turnsQuicker(double w, double turn, double dt) {
        double keep = Math.exp(-dt / LATELY);
        shouldTurn = keep * shouldTurn + turn * dt;
        didTurn = keep * didTurn + w - lastTurn;
        lastTurn = w;
        double size = shouldTurn * shouldTurn;
        return size > CLEAR_TURN * CLEAR_TURN && didTurn * shouldTurn > FREE * size;
    }

    /** One step of a Kalman filter for the four numbers, on top of the filter for the speed in one direction. */
    private void learn(int axis) {
        double[] seen = this.seen[axis], uneven = loads.uneven;
        double off = filters[axis].off, usual = filters[axis].usual;
        for (int i = 0; i < ALL; i++) {
            shares[i] = 0;
            for (int k = 0; k < ALL; k++) shares[i] += unsure[i][k] * seen[k];
            usual += seen[i] * shares[i];
            off -= seen[i] * changes[i]; // what the directions before have already explained
        }
        for (int i = 0; i < ALL; i++) {
            double was = i == LATE ? late : uneven[i], most = i == LATE ? LATEST : MOST;
            double now = Math.max(-most, Math.min(most, was + shares[i] / usual * off));
            if (i == LATE) late = now;
            else uneven[i] = now;
            changes[i] += now - was;
            for (int k = 0; k < 3; k++) filters[k].follow(traces[k], i, now - was);
            for (int k = 0; k < ALL; k++) unsure[i][k] -= shares[i] * shares[k] / usual;
        }
    }
}
