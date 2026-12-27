package io.github.rejatkrishnan.lodestar.control;

import java.util.Arrays;

/**
 * Finds out how much grip the floor has while the robot drives.
 *
 * <p>It follows the robot once for each of many floors, from very slippery to as good as the one where the robot was tuned, and sees
 * which of them foretells the speed best. For each floor it works out what every wheel does. On a slippery floor that takes about a
 * tenth of a second of pushing hard. Gentle pushes say nothing, because they arrive on any floor. A robot that gains too little speed
 * then is only heavier than it was. And a robot that pushes in vain may stand at a wall, or slide along one. So it only learns from
 * the direction in which it gains speed, or loses it. That may be to the side. Many robots only ever slip in bends, or when they brake.
 */
final class FloorFinder {
    /** So many floors, and how much grip the most slippery one has, compared with the one where the robot was tuned. */
    static final int FLOORS = 13;
    private static final double LEAST = 0.18;

    /**
     * The usual floor is so many times likelier than one that is almost like it before the robot has pushed. Floors with less grip are
     * less likely still. This is how far below 1 the grip is as a rule, a logarithm.
     */
    private static final double USUAL = 3, BELOW = 0.7;

    /** Rather a little slower than too fast: the floor has less grip than it thinks with this probability. */
    private static final double CAREFUL = 0.4;

    /** As long as the usual floor explains the readings nearly as well as the best other one, a logarithm, it is the usual one. */
    private static final double NEARLY = 0.1;

    /** The robot plans with much less than all the grip, so a little less than usual changes nothing. */
    private static final double ALIKE = 0.95;

    /** What {@link DriveModel#holds} is for most robots, and by which share it differs. */
    private static final double HOLDS = 1.1, DIFFERS = 0.3;

    /** Pushes that ask for less than the first share of the grip don't count. Those that ask for more than the second one count in full. */
    private static final double GENTLE = 0.7, HARD = 1.2;

    /**
     * When the floor seems to have less than this share of the usual grip, gentler pushes count, too. The robot hardly pushes any harder
     * then, so it would never find out that it was wrong.
     */
    private static final double LOW = 0.5;

    /** A reading counts for no more than one that is twice as far off as usual. Something else happened then. */
    private static final double ODD = 4;

    /**
     * What it takes to learn from a push: the robot must gain so much speed by it at first, in in/s. From then on it must gain so much,
     * and move so fast that way. To the side it may gain no more than the third number and this share of it. That is about the last
     * pushes: they fade within so many seconds.
     */
    private static final double GAINS = 2, KEEPS = 1, ASIDE = 1.5, BENDS = 0.3, FADES = 0.1;

    /** A robot that moves faster than this, in in/s, brakes or drives around a bend. Slower than that, it may as well bounce off a wall. */
    private static final double FREE = 10;

    /** It is never surer than this, a logarithm, and remembers for so many seconds of pushing. The next tiles may be cleaner. */
    private static final double SUREST = 12, MEMORY = 20;

    /** How much grip each floor has, see {@link #grip}, and how likely that is at first. */
    private final double[] floors = new double[FLOORS], first = new double[FLOORS];

    private final WheelLoads loads;

    /** {@link DriveModel#holds}, or 1 while that is being measured. */
    private final double holds;

    private final boolean tuning;

    /** For each direction and floor: speed, push, rockSpeed and rock, as in {@link AxisFilter}. */
    private final double[][][] robots = new double[2][FLOORS][4];

    /** How unsure they are, which is the same for all of them. */
    private final AxisFilter[] shared = {new AxisFilter(1, 100, 8, 100, 200, 1.44), new AxisFilter(1, 100, 8, 100, 200, 1.44)};

    /** The speed at the last reading, what the robot gained by its last pushes, and what it would have gained if no wheel ever slipped. */
    private double lastX, lastY, gainedX, gainedY, wantedX, wantedY;

    private boolean gains;

    /** Logarithms: how likely each floor makes the readings, compared with the best one. */
    private final double[] likely = new double[FLOORS];

    /**
     * How badly each floor foretold the last reading, its share of the probability, and how a push speeds the robot up on it. All of
     * them are only for a moment.
     */
    private final double[] off = new double[FLOORS], odds = new double[FLOORS], does = new double[3];

    /**
     * How much grip this floor has, compared with the one where the robot was tuned. 1 means the same. While it is being tuned, this
     * is {@link DriveModel#holds}. It is passed on to {@link WheelLoads#floor}.
     */
    private double grip = 1;

    /**
     * @param loads what each wheel carries
     * @param holds {@link DriveModel#holds}
     * @param tuning true to measure that, from how the robot moves while it is tuned. {@code holds} is 1 then.
     */
    FloorFinder(WheelLoads loads, double holds, boolean tuning) {
        this.loads = loads;
        this.holds = holds;
        this.tuning = tuning;
        double from = tuning ? HOLDS / 2.5 : LEAST, to = tuning ? HOLDS * 2.5 : 1;
        for (int i = 0; i < FLOORS; i++) {
            floors[i] = from * Math.pow(to / from, i / (FLOORS - 1.0));
            double differs = tuning ? Math.log(floors[i] / HOLDS) / DIFFERS : Math.log(floors[i]) / BELOW;
            first[i] = Math.exp(-differs * differs / 2) * (tuning || i < FLOORS - 1 ? 1 : USUAL);
        }
    }

    void reset(double vx, double vy) {
        shared[0].reset(vx);
        shared[1].reset(vy);
        startAgain(vx, vy);
        for (int i = 0; i < FLOORS; i++) {
            for (double[][] axis : robots) Arrays.fill(axis[i], 0);
            robots[0][i][0] = vx;
            robots[1][i][0] = vy;
        }
    }

    /** Keeps in mind what it knows now, because what it learns from here on may be wrong. */
    void remember(Memory memory) {
        System.arraycopy(likely, 0, memory.likely, 0, FLOORS);
        memory.grip = grip;
    }

    /** Forgets what it has learned since then. */
    void goBackTo(Memory memory) {
        System.arraycopy(memory.likely, 0, likely, 0, FLOORS);
        loads.floor = grip = memory.grip;
    }

    /**
     * Takes in a reading.
     *
     * @param push what the motors did to the wheels since the last one
     * @param pushX how quickly that should have made the robot faster, and {@code pushY} to the left, in in/s^2
     * @param leanX how far the robot leaned back, and {@code leanY} to the right
     * @param c cosine and
     * @param s sine of how far the robot turned the other way since the last reading
     * @param rocksX how often the robot rocks per second when it drives ahead, and {@code rocksY} to the side
     * @param blurs how far off this reading may be in each direction, because nobody knows exactly when it was taken
     * @param along how fast the robot moves in the direction of that push, for certain. Below 0 while it brakes, and 0 while it only gets
     *     back to where it was.
     * @param speed how fast it moves at all, or 0 in that case
     * @param learns false if this says nothing about the floor
     */
    void listen(double vx, double vy, WheelLoads.Push push, double pushX, double pushY, double leanX, double leanY,
            double c, double s, double dt, double rocksX, double rocksY, double[] blurs, double along, double speed, boolean learns) {
        shared[0].rocks = rocksX;
        shared[1].rocks = rocksY;
        for (int axis = 0; axis < 2; axis++) shared[axis].blur = blurs[axis];
        for (AxisFilter f : shared) {
            f.moveOn(dt);
            f.settle(0); // what one floor gets wrong says nothing about the others
        }
        // While the robot is tuned, nobody knows yet how much better its wheels hold when they brake.
        if (learns) gain(vx, vy, pushX, pushY, along > KEEPS || speed > FREE && !tuning, c, s, dt);
        else startAgain(vx, vy);
        double gained = Math.max(1e-9, Math.hypot(gainedX, gainedY));
        double ahead = gainedX / gained / Math.sqrt(shared[0].usual), left = gainedY / gained / Math.sqrt(shared[1].usual);
        for (int i = 0; i < FLOORS; i++) {
            double[] x = robots[0][i], y = robots[1][i];
            double forward = x[0] * c - y[0] * s;
            y[0] = x[0] * s + y[0] * c;
            x[0] = forward;
            tryOn(floors[i], push, leanX, leanY);
            double offX = shared[0].foretell(x, vx, does[0], dt), offY = shared[1].foretell(y, vy, does[1], dt);
            shared[0].correct(x, offX);
            shared[1].correct(y, offY);
            double wrong = offX * ahead + offY * left;
            off[i] = Math.min(ODD, wrong * wrong);
        }
        double hard = push.use / holds / (tuning ? 1 : Math.min(1, grip / LOW));
        if (gains && hard > GENTLE) judge(Math.min(1, (hard - GENTLE) / (HARD - GENTLE)) / 2, Math.exp(-dt / MEMORY));
        loads.floor = grip;
    }

    /** Works out what a push does to the robot on a floor with this much grip. */
    private void tryOn(double floor, WheelLoads.Push push, double leanX, double leanY) {
        if (tuning) {
            // Nobody knows yet what each wheel carries, so all of them slip together.
            double arrives = WheelSolver.arrives(push.use / floor);
            does[0] = push.asked[0] * arrives;
            does[1] = push.asked[1] * arrives;
        } else {
            loads.floor = floor;
            loads.act(push, leanX, leanY, loads.uneven, does);
        }
    }

    private void startAgain(double vx, double vy) {
        lastX = vx;
        lastY = vy;
        gainedX = gainedY = wantedX = wantedY = 0;
        gains = false;
    }

    /** Finds out whether the robot gains speed by its last pushes, and in the direction of them. It has to move for that. */
    private void gain(double vx, double vy, double ax, double ay, boolean moves, double c, double s, double dt) {
        double fade = Math.exp(-dt / FADES), gained = gainedX, wanted = wantedX;
        gainedX = fade * (gained * c - gainedY * s) + vx - (lastX * c - lastY * s);
        gainedY = fade * (gained * s + gainedY * c) + vy - (lastX * s + lastY * c);
        wantedX = fade * (wanted * c - wantedY * s) + ax * dt;
        wantedY = fade * (wanted * s + wantedY * c) + ay * dt;
        lastX = vx;
        lastY = vy;
        double all = Math.max(1e-9, Math.hypot(wantedX, wantedY));
        double ahead = (gainedX * wantedX + gainedY * wantedY) / all, aside = Math.abs(gainedX * wantedY - gainedY * wantedX) / all;
        gains = ahead > (gains ? KEEPS : GAINS) && moves && aside < ASIDE + BENDS * ahead;
    }

    /** Finds the floor of which it is this likely that the real one has even less grip. */
    private void judge(double counts, double keep) {
        double best = -Double.MAX_VALUE, sum = 0;
        for (int i = 0; i < FLOORS; i++) best = Math.max(best, likely[i] = keep * likely[i] - counts * off[i]);
        for (int i = 0; i < FLOORS; i++) {
            likely[i] = Math.max(-SUREST, likely[i] - best);
            sum += odds[i] = Math.exp(likely[i]) * first[i];
        }
        int i = 0, last = FLOORS - 1;
        double below = sum * (tuning ? 0.5 : CAREFUL);
        while (i < last && below > odds[i]) below -= odds[i++];
        // Each floor stands for all those that are closest to it.
        double beside = Math.max(i == 0 ? 0 : -0.5, Math.min(i == last ? 0 : 0.5, below / odds[i] - 0.5));
        grip = floors[i] * Math.pow(floors[1] / floors[0], beside);
        if (!tuning && (likely[last] > -NEARLY || grip > ALIKE)) grip = 1;
    }
}
