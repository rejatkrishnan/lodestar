package io.github.rejatkrishnan.lodestar.control;

import java.util.Arrays;

/**
 * Finds out how much grip the floor has while the robot drives.
 *
 * <p>It follows the robot once for each of many floors, from very slippery to as good as the one where the robot was tuned, and sees
 * which of them foretells the speed best. On a slippery floor that takes about a tenth of a second of pushing hard. Gentle pushes say
 * nothing, because they arrive on any floor. A robot that gains too little speed then is only heavier than it was. And a robot that
 * pushes in vain may stand at a wall, or slide along one. So it only learns from the direction in which it gains speed.
 */
final class FloorFinder {
    /** So many floors, and how much grip the most slippery one has, compared with the one where the robot was tuned. */
    private static final int FLOORS = 13;
    private static final double LEAST = 0.18;

    /** The usual floor is so many times likelier than each of the others before the robot has pushed. */
    private static final double USUAL = 3;

    /** Rather a little slower than too fast: the floor has less grip than it thinks with this probability. */
    private static final double CAREFUL = 0.4;

    /** As long as the usual floor explains the readings nearly as well as the best other one, a logarithm, it is the usual one. */
    private static final double NEARLY = 0.1;

    /** The robot plans with much less than all the grip, so a little less than usual changes nothing. */
    private static final double ALIKE = 0.95;

    /** What {@link DriveModel#holds} is for most robots, and by which share it differs. */
    private static final double HOLDS = 1.1, DIFFERS = 0.3;

    /** Pushes that ask for less than the first share of the grip do not count, and those that ask for more than the second one do in full. */
    private static final double GENTLE = 0.7, HARD = 1.2;

    /** A reading counts for no more than one that is twice as far off as usual. Something else happened then. */
    private static final double ODD = 4;

    /**
     * What it takes to learn from a push: the robot must gain so much speed by it at first, in in/s. From then on it must gain so much,
     * and move so fast that way. To the side it may gain no more than the third number and this share of it. That is about the last
     * pushes: they fade within so many seconds.
     */
    private static final double GAINS = 2, KEEPS = 1, ASIDE = 1.5, BENDS = 0.3, FADES = 0.1;

    /** It is never surer than this, a logarithm, and remembers for so many seconds of pushing. The next tiles may be cleaner. */
    private static final double SUREST = 12, MEMORY = 20;

    /** How hard the wheels can push on each floor, compared with the hardest push that the tuner saw, and how likely it is at first. */
    private final double[] floors = new double[FLOORS], first = new double[FLOORS];

    /** The same for the floor where the robot was tuned, or 1 while it is being tuned. */
    private final double usual;

    private final boolean tuning;

    /** For each direction and floor: speed, push, rockSpeed and rock, as in {@link AxisFilter}. */
    private final double[][][] robots = new double[2][FLOORS][4];

    /** How unsure they are, which is the same for all of them. */
    private final AxisFilter[] shared = {new AxisFilter(1, 8, 500, 200, 1.44), new AxisFilter(1, 8, 500, 200, 1.44)};

    /** The speed at the last reading, what the robot gained by its last pushes, and what it would have gained if no wheel ever slipped. */
    private double lastX, lastY, gainedX, gainedY, wantedX, wantedY;

    private boolean gains;

    /** Logarithms: how likely each floor makes the readings, compared with the best one. */
    private final double[] likely = new double[FLOORS];

    /** How badly each floor foretold the last reading, and its share of the probability, both only for a moment. */
    private final double[] off = new double[FLOORS], odds = new double[FLOORS];

    private double grip = 1;

    /** @param holds {@link DriveModel#holds} */
    FloorFinder(double holds) {
        this(holds, false);
    }

    /** One that measures {@link DriveModel#holds}, from how the robot moves while it is tuned. */
    static FloorFinder whileTuning() {
        return new FloorFinder(1, true);
    }

    private FloorFinder(double usual, boolean tuning) {
        this.usual = usual;
        this.tuning = tuning;
        double from = tuning ? HOLDS / 2.5 : LEAST * usual, to = tuning ? HOLDS * 2.5 : usual;
        for (int i = 0; i < FLOORS; i++) {
            floors[i] = from * Math.pow(to / from, i / (FLOORS - 1.0));
            double differs = Math.log(floors[i] / HOLDS) / DIFFERS;
            first[i] = tuning ? Math.exp(-differs * differs / 2) : i == FLOORS - 1 ? USUAL : 1;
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

    /**
     * Takes in a reading.
     *
     * @param ax what the motors would do to the robot if its wheels never slipped, forward and
     * @param ay to the left
     * @param use the same as a share of the hardest push that the tuner saw
     * @param c cosine and
     * @param s sine of how far the robot turned the other way since the last reading
     * @param rocksX how often the robot rocks per second when it drives ahead, and {@code rocksY} to the side
     * @param speed how fast the robot moves in the direction of that push, for certain. 0 while it only gets back to where it was.
     * @param learns false if this says nothing about the floor
     */
    void listen(double vx, double vy, double ax, double ay, double use, double c, double s, double dt, double rocksX, double rocksY,
            double speed, boolean learns) {
        shared[0].rocks = rocksX;
        shared[1].rocks = rocksY;
        for (AxisFilter f : shared) {
            f.moveOn(dt);
            f.settle(0); // what one floor gets wrong says nothing about the others
        }
        if (learns) gain(vx, vy, ax, ay, speed, c, s, dt);
        else startAgain(vx, vy);
        double gained = Math.max(1e-9, Math.hypot(gainedX, gainedY));
        double ahead = gainedX / gained / Math.sqrt(shared[0].usual), left = gainedY / gained / Math.sqrt(shared[1].usual);
        for (int i = 0; i < FLOORS; i++) {
            double[] x = robots[0][i], y = robots[1][i];
            double forward = x[0] * c - y[0] * s, arrives = WheelSolver.arrives(use / floors[i]);
            y[0] = x[0] * s + y[0] * c;
            x[0] = forward;
            double offX = shared[0].foretell(x, vx, ax * arrives, dt), offY = shared[1].foretell(y, vy, ay * arrives, dt);
            shared[0].correct(x, offX);
            shared[1].correct(y, offY);
            double wrong = offX * ahead + offY * left;
            off[i] = Math.min(ODD, wrong * wrong);
        }
        double hard = use / usual;
        if (gains && hard > GENTLE) judge(Math.min(1, (hard - GENTLE) / (HARD - GENTLE)) / 2, Math.exp(-dt / MEMORY));
    }

    private void startAgain(double vx, double vy) {
        lastX = vx;
        lastY = vy;
        gainedX = gainedY = wantedX = wantedY = 0;
        gains = false;
    }

    /** Finds out whether the robot gains speed by its last pushes, and in the direction of them. */
    private void gain(double vx, double vy, double ax, double ay, double speed, double c, double s, double dt) {
        double fade = Math.exp(-dt / FADES), gained = gainedX, wanted = wantedX;
        gainedX = fade * (gained * c - gainedY * s) + vx - (lastX * c - lastY * s);
        gainedY = fade * (gained * s + gainedY * c) + vy - (lastX * s + lastY * c);
        wantedX = fade * (wanted * c - wantedY * s) + ax * dt;
        wantedY = fade * (wanted * s + wantedY * c) + ay * dt;
        lastX = vx;
        lastY = vy;
        double all = Math.max(1e-9, Math.hypot(wantedX, wantedY));
        double ahead = (gainedX * wantedX + gainedY * wantedY) / all, aside = Math.abs(gainedX * wantedY - gainedY * wantedX) / all;
        gains = ahead > (gains ? KEEPS : GAINS) && speed > KEEPS && aside < ASIDE + BENDS * ahead;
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
        grip = floors[i] * Math.pow(floors[1] / floors[0], beside) / usual;
        if (!tuning && (likely[last] > -NEARLY || grip > ALIKE)) grip = 1;
    }

    /**
     * How much grip this floor has, compared with the one where the robot was tuned. 1 means the same. While it is being tuned, this
     * is {@link DriveModel#holds}.
     */
    double grip() {
        return grip;
    }
}
