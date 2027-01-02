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
 *
 * <p>A robot with plain wheels turns before it drives, and its tires have to push its weight to the side for that. So it also learns from
 * its turns on the spot, and from sliding to the outside of a bend. When the floor holds again, such a robot finds that out because it
 * always starts a little harder than it thinks the floor can take.
 */
final class FloorFinder {
    /** So many floors, and how much grip the most slippery one has, compared with the one where the robot was tuned. */
    static final int FLOORS = 13;
    private static final double LEAST = 0.18;

    /** In which direction the robot goes, or that it turns. */
    private static final int X = 0, Y = 1, TURNS = 2;

    /** What counts as much as one in/s when it turns, in rad/s. */
    private static final double TURN = 0.1;

    /**
     * The usual floor is so many times likelier than one that is almost like it before the robot has pushed. Floors with less grip are
     * less likely still. This is how far below 1 the grip is as a rule, a logarithm.
     */
    private static final double USUAL = 3, BELOW = 0.7;

    /** Rather a little slower than too fast: the floor has less grip than it thinks with this probability. */
    private static final double CAREFUL = 0.4;

    /** As long as the usual floor explains the readings nearly as well as the best other one, a logarithm, it is the usual one. */
    private static final double NEARLY = 0.1;

    /**
     * The same with plain wheels. How those turn also depends on a lot that nobody knows exactly, so it takes more to doubt the usual
     * floor. And it takes even more if the floor seems to hold more than this share of what the usual one does, by the last number for
     * each 1.0 above that: a robot that turns hard while it brakes slides to the side a little on any floor.
     */
    private static final double NEARLY_IF_PLAIN = 0.5, SLIPPERY = 0.6, LESS_SURE = 10;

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

    /** The same with plain wheels, which never push much harder than the floor holds, as far as the robot knows. */
    private static final double LOW_IF_PLAIN = 1.2;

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

    /** With plain wheels it is never surer than this, so it notices sooner that a floor holds again. */
    private static final double SUREST_IF_PLAIN = 5;

    /**
     * Each time such a robot comes to rest, it is only this share as sure any more that it isn't on the usual floor. Otherwise one that
     * can't push hard would never find out that the floor holds again. If it doesn't, the next turn or start shows that at once.
     */
    private static final double STILL_SURE = 0.5;

    /** It rests when it is slower than the first number, until it is faster than the second one, in in/s. */
    private static final double RESTS = 1, SETS_OUT = 5;

    /** But then it believes in more grip only bit by bit. So many seconds of pushing take it up to 2.7 times as much. */
    private static final double RISES = 0.15;

    /**
     * Weak motors never push plain wheels so hard that it counts. But it also counts in full when a robot that should have become faster
     * by so many in/s lately only got this share of that, two times one after the other. The rest has to be more than readings are off,
     * and the last number says how much more, squared.
     */
    private static final double CLEAR = 10, ARRIVES = 0.75, SURE = 4;

    /** How much grip each floor has, see {@link #grip}, and how likely that is at first. */
    private final double[] floors = new double[FLOORS], first = new double[FLOORS];

    private final WheelLoads loads;

    /** {@link DriveModel#holds}, or 1 while that is being measured. */
    private final double holds;

    private final boolean tuning, plain;

    /** For each direction and floor: speed, push, rockSpeed and rock, as in {@link AxisFilter}. */
    private final double[][][] robots;

    /** How unsure they are, which is the same for all of them. */
    private final AxisFilter[] shared;

    /** The speed at the last reading, what the robot gained by its last pushes, and what it would have gained if no wheel ever slipped. */
    private double lastX, lastY, gainedX, gainedY, wantedX, wantedY;

    private boolean gains, lacks, lacked; // whether it gains speed, and whether it gains far too little, now and at the last reading

    /** What {@link #turns} has said, and then the same numbers as above for a turn. */
    private double turns, pushTurn, lastTurn, gainedTurn, wantedTurn;

    private boolean learnsFromTurn, slipsAside, gainsTurn, rests;

    /** Logarithms: how likely each floor makes the readings, compared with the best one. */
    private final double[] likely = new double[FLOORS];

    /**
     * How badly each floor foretold the last reading, as far as that counts, its share of the probability, and how a push speeds the robot
     * up on it. All of them are only for a moment.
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
     * @param plain true if the robot has plain wheels. Then it also learns from how the robot turns, see {@link #turns}.
     */
    FloorFinder(WheelLoads loads, double holds, boolean tuning, boolean plain) {
        robots = new double[plain ? 3 : 2][FLOORS][4];
        shared = new AxisFilter[robots.length];
        shared[X] = new AxisFilter(1, 100, 8, 100, 200, 1.44);
        shared[Y] = new AxisFilter(1, 100, 8, 100, 200, 1.44);
        if (plain) shared[TURNS] = new AxisFilter(TURN, 100, 8, 100, 1.5, 0.11);
        this.loads = loads;
        this.holds = holds;
        this.tuning = tuning;
        this.plain = plain;
        double from = tuning ? HOLDS / 2.5 : LEAST, to = tuning ? HOLDS * 2.5 : 1;
        for (int i = 0; i < FLOORS; i++) {
            floors[i] = from * Math.pow(to / from, i / (FLOORS - 1.0));
            double differs = tuning ? Math.log(floors[i] / HOLDS) / DIFFERS : Math.log(floors[i]) / BELOW;
            first[i] = Math.exp(-differs * differs / 2) * (tuning || i < FLOORS - 1 ? 1 : USUAL);
        }
    }

    void reset(double vx, double vy, double w) {
        double[] speeds = {vx, vy, w};
        for (int axis = 0; axis < robots.length; axis++) {
            shared[axis].reset(speeds[axis]);
            for (double[] robot : robots[axis]) {
                Arrays.fill(robot, 0);
                robot[0] = speeds[axis];
            }
        }
        startAgain(vx, vy);
        startTurnAgain(w);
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
     * Says how a robot with plain wheels turns. This comes before {@link #listen}. Such a robot turns toward its way before it drives. So
     * on a slippery floor it has to find that out from its first turn, or it can't stop that in time.
     *
     * @param w how fast it turns left, and
     * @param push how quickly its motors should have made it turn faster, in rad/s^2
     * @param learns false if this says nothing about the floor
     * @param slips true if it slides to the outside of a bend, much faster than it should. That alone says something about the floor.
     */
    void turns(double w, double push, boolean learns, boolean slips) {
        turns = w;
        pushTurn = push;
        learnsFromTurn = learns;
        slipsAside = slips;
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
        for (int axis = 0; axis < robots.length; axis++) shared[axis].blur = blurs[axis];
        for (AxisFilter f : shared) {
            f.moveOn(dt);
            f.settle(0); // what one floor gets wrong says nothing about the others
        }
        double slides = vy;
        if (plain) {
            vy = 0; // nothing pushes it to the side
            if (!tuning) rest(vx);
        }
        // While the robot is tuned, nobody knows yet how much better its wheels hold when they brake.
        if (learns) gain(vx, vy, pushX, pushY, along > KEEPS || speed > FREE && !tuning, c, s, dt);
        else startAgain(vx, vy);
        if (plain && learnsFromTurn) gainTurn(dt);
        else startTurnAgain(turns);
        double gained = Math.max(1e-9, Math.hypot(gainedX, gainedY));
        double ahead = gainedX / gained / Math.sqrt(shared[0].usual), left = gainedY / gained / Math.sqrt(shared[1].usual);
        double hard = push.use / holds / (tuning || plain && grip == 1 ? 1 : Math.min(1, grip / (plain ? LOW_IF_PLAIN : LOW)));
        double counts = hard > GENTLE ? Math.min(1, (hard - GENTLE) / (HARD - GENTLE)) / 2 : 0;
        double countsTurn = gainsTurn ? counts : 0, countsSlide = slipsAside ? 0.5 : countsTurn;
        if (!gains) counts = 0;
        else if (plain && lacks) counts = 0.5;
        for (int i = 0; i < FLOORS; i++) {
            double[] x = robots[0][i], y = robots[1][i];
            double forward = x[0] * c - y[0] * s;
            y[0] = x[0] * s + y[0] * c;
            x[0] = forward;
            tryOn(floors[i], push, leanX, leanY);
            if (plain) {
                loads.slide(push, vx, y[0], turns, dt, does);
                vy = slides;
            }
            double offX = shared[0].foretell(x, vx, does[0], dt), offY = shared[1].foretell(y, vy, does[1], dt);
            shared[0].correct(x, offX);
            shared[1].correct(y, offY);
            double wrong = offX * ahead + offY * left;
            off[i] = counts * Math.min(ODD, wrong * wrong);
            if (plain) {
                double[] w = robots[TURNS][i];
                double offTurn = shared[TURNS].foretell(w, turns, does[2], dt);
                shared[TURNS].correct(w, offTurn);
                double slid = offY * offY / shared[Y].usual;
                if (!slipsAside) slid += offTurn * offTurn / shared[TURNS].usual;
                off[i] += countsSlide * Math.min(ODD, slid);
            }
        }
        double before = grip;
        if (counts + countsSlide > 0) judge(Math.exp(-dt / MEMORY));
        if (plain && !tuning) grip = Math.min(grip, before * Math.exp(dt / RISES));
        loads.floor = grip;
    }

    /** Each time the robot comes to rest, it is less sure about the floor. */
    private void rest(double vx) {
        double fast = Math.max(Math.abs(vx), Math.abs(turns) / TURN);
        boolean rested = rests;
        rests = fast < (rested ? SETS_OUT : RESTS);
        if (!rests || rested) return;
        likely[FLOORS - 1] *= STILL_SURE;
        Arrays.fill(off, 0);
        if (grip < 1) judge(1);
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
        gains = lacks = lacked = false;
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
        if (!plain) return;
        double misses = all - ahead;
        boolean few = all > CLEAR && misses > (1 - ARRIVES) * all && misses * misses > SURE * shared[X].usual;
        lacks = few && lacked;
        lacked = few;
    }

    private void startTurnAgain(double w) {
        lastTurn = w;
        gainedTurn = wantedTurn = 0;
        gainsTurn = false;
    }

    /** The same as {@link #gain} for a turn. */
    private void gainTurn(double dt) {
        double fade = Math.exp(-dt / FADES);
        gainedTurn = fade * gainedTurn + turns - lastTurn;
        wantedTurn = fade * wantedTurn + pushTurn * dt;
        lastTurn = turns;
        double way = Math.signum(wantedTurn);
        boolean moves = turns * way > TURN * KEEPS || Math.abs(turns) > TURN * FREE;
        gainsTurn = gainedTurn * way > TURN * (gainsTurn ? KEEPS : GAINS) && moves;
    }

    /** Finds the floor of which it is this likely that the real one has even less grip. */
    private void judge(double keep) {
        double best = -Double.MAX_VALUE, sum = 0;
        for (int i = 0; i < FLOORS; i++) best = Math.max(best, likely[i] = keep * likely[i] - off[i]);
        for (int i = 0; i < FLOORS; i++) {
            likely[i] = Math.max(plain ? -SUREST_IF_PLAIN : -SUREST, likely[i] - best);
            sum += odds[i] = Math.exp(likely[i]) * first[i];
        }
        int i = 0, last = FLOORS - 1;
        double below = sum * (tuning ? 0.5 : CAREFUL);
        while (i < last && below > odds[i]) below -= odds[i++];
        // Each floor stands for all those that are closest to it.
        double beside = Math.max(i == 0 ? 0 : -0.5, Math.min(i == last ? 0 : 0.5, below / odds[i] - 0.5));
        grip = floors[i] * Math.pow(floors[1] / floors[0], beside);
        double nearly = plain ? NEARLY_IF_PLAIN + LESS_SURE * Math.max(0, grip - SLIPPERY) : NEARLY;
        if (!tuning && (likely[last] > -nearly || grip > ALIKE)) grip = 1;
    }
}
