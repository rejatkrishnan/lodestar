package io.github.rejatkrishnan.lodestar.control;

import java.util.Arrays;
import java.util.List;

/**
 * Pushes the robot a little one way and back again, and sees which {@link Explanation} foretells best where it goes. Then it does the same
 * with another push, the one that tells most.
 */
final class WiringTest {
    /**
     * What the front left, front right, back left and back right wheel do in each push. In the first one, the front wheels push against
     * the back ones. That does not move the robot at all if its cables are right, and most of the others are easy to tell apart by it.
     * Then come ahead, to the left, around, and the first two of these once more, but gently.
     */
    private static final double[][] PUSHES = {{1, 1, -1, -1}, {1, 1, 1, 1}, {-1, 1, 1, -1}, {-1, 1, -1, 1}, {1, 1, 1, 1}, {-1, 1, 1, -1}};
    private static final int AHEAD = 1, AROUND = 3, GENTLE = 4;

    /** A push goes one way for so many seconds, and then the other way just as long. The gentle ones take longer. */
    private static final double LASTS = 0.12, LASTS_GENTLY = 0.25;

    /**
     * It pushes with this share of the robot's grip, or with this share of the hardest push that the robot allows itself. To make up for
     * the rollers, it adds about half of what they hold back.
     */
    private static final double GRIP = 0.6, HARDEST = 0.8, ROLLERS = 0.5;

    /** A gentle push has so many volts more than it takes to move at all. The rollers hold the robot back then, but only sideways. */
    private static final double MORE = 0.5;

    /**
     * When a robot with plain wheels turns around, its wheels also have to keep their place. On a slippery floor, they slide to the side
     * then, and that looks as if its strafe odometry wheel were wrong. So it only turns with this share of any other push, but for longer.
     * If the floor seems to have less grip than usual, it is that much less.
     */
    private static final double TURNS_GENTLY = 0.3;

    /** An explanation may be wrong by so many inches, by this share of the way that it foretells, and by less than that sideways. */
    private static final double INCHES = 0.12, SHARE = 0.2, SHARE_BESIDE = 0.07;

    /** Mistakes much larger than usual happen, too. So they count for less than a bell curve would say, and never for more than this. */
    private static final double ODD = 2, MOST = 9;

    /** So many points speak against something that holds the robot firmly, and twice as many against something that lets go meanwhile. */
    private static final double HOLDS = 2.5;

    /** Two explanations are apart by no more than so many points after a push. Those with so many points more than the best don't count. */
    private static final double APART = 6, HOPELESS = 8;

    /** Another push is worth it if it brings so many points. One that was used before brings less, because it would only say the same. */
    private static final double WORTH = 0.3, AGAIN = 0.5;

    /** So many seconds pass between two pushes. */
    private static final double BETWEEN = 0.03;

    private final Explanation.Workshop shop;
    private final List<Explanation> all;
    private final boolean gyro, gently;
    private double[][][] foretold; // for each push and each explanation, where it takes the robot
    private final double[] powers = new double[4], ports = new double[4], beside = new double[4];
    private final int[] used = new int[PUSHES.length];
    private int push;
    private double floor = 1;

    // What the last score() has found
    private double points, misses, held;

    /**
     * @param gyro whether somebody will ask the hub's gyro how the robot turns
     * @param wheels false if the robot goes by the encoders of its drive motors, which don't count how it slides to the side
     */
    WiringTest(Explanation.Workshop shop, List<Explanation> all, boolean gyro, boolean wheels) {
        this.shop = shop;
        this.all = all;
        this.gyro = gyro;
        gently = shop.model.plain && wheels;
    }

    /** How many different pushes there are. */
    static int pushes() {
        return PUSHES.length;
    }

    /** @param floor how much grip the floor seems to have, compared with the one where the robot was tuned */
    void begin(double floor) {
        this.floor = floor;
        foretold = new double[PUSHES.length][all.size()][4];
        Arrays.fill(used, 0);
        push = shop.twoMotors ? AROUND : 0;
    }

    /** Two motors can only push the robot ahead and around. */
    private boolean canDo(int push) {
        return !shop.twoMotors || push == AHEAD || push == AROUND || push == GENTLE;
    }

    /** From now on it is this push. */
    void take(int next) {
        push = next;
        used[push]++;
    }

    /** The last one was cut short, so it doesn't count. */
    void takeBack() {
        used[push]--;
    }

    int push() {
        return push;
    }

    /** How many seconds it goes one way. */
    double lasts() {
        return lasts(push);
    }

    private double lasts(int push) {
        return push >= GENTLE || turnsGently(push) ? LASTS_GENTLY : LASTS;
    }

    private boolean turnsGently(int push) {
        return push == AROUND && gently;
    }

    /**
     * The powers of the four wheels, so many seconds after the push began.
     *
     * @param hardest how hard the robot may push, in in/s^2
     */
    double[] powers(double since, double volts, double hardest) {
        double lasts = lasts(push);
        return powers(push, since < lasts ? 1 : since < 2 * lasts ? -1 : 0, volts, hardest);
    }

    private double[] powers(int push, int way, double volts, double hardest) {
        DriveModel m = shop.model;
        double harder = Math.min(GRIP * m.maxAccelX, HARDEST * hardest) * (turnsGently(push) ? TURNS_GENTLY * floor : 1);
        double gives = push >= GENTLE ? m.kSx + m.rollers + MORE
                : (push == AROUND ? m.kSw : m.kSx + ROLLERS * m.rollers) + m.kAx * harder;
        double power = way * Math.min(1, gives / Math.max(8, volts));
        for (int i = 0; i < 4; i++) powers[i] = power * PUSHES[push][i];
        return powers;
    }

    /** Works out where each of the imaginary robots goes with this push if it has stood still. After that, it stands still again. */
    void foretell(int push, Explanation now, double hardest) {
        now.toPorts(powers(push, 1, 12, hardest), ports);
        for (int i = 0; i < all.size(); i++) {
            Explanation one = all.get(i);
            one.rest();
            for (double left = lasts(push); left > 1e-6; left -= Explanation.STEP) {
                double seconds = Math.min(left, Explanation.STEP);
                one.drive(ports, 12, 0, seconds);
                one.look(0, 1, seconds);
            }
            System.arraycopy(one.goes, 0, foretold[push][i], 0, 4);
            if (gyro) foretold[push][i][3] = Explanation.ARM * one.turned();
            one.rest();
        }
    }

    /**
     * Compares where the robot went with what each explanation foretold, and writes down what speaks against it.
     *
     * @param most how many points one of them can get at most for this
     */
    void judge(double[] real, boolean secondHalf, double most) {
        for (Explanation one : all) {
            if (!one.possible) continue;
            score(one.goes, real, secondHalf ? one.held : 0);
            one.held = held;
            one.misses += misses;
            one.against += Math.min(most, points);
        }
    }

    /**
     * Counts the points that speak against going to {@code should} when the robot goes to {@code goes} instead.
     *
     * <p>Something may have held it. Then it moves less far than it should, but in no other way. That costs less than being wrong.
     */
    private void score(double[] should, double[] goes, double heldBefore) {
        double all = Explanation.dot(should, should), far = Math.sqrt(all);
        double share = all < 1e-4 ? 1 : Explanation.dot(goes, should) / all; // of the way that it should have gone
        for (int i = 0; i < 4; i++) beside[i] = goes[i] - share * should[i];
        double along = far / (INCHES + SHARE * far), aside = Explanation.size(beside) / (INCHES + SHARE_BESIDE * far);
        points = misses = speaks((1 - share) * along, aside);
        held = 0;
        if (share < 1) {
            double holds = 1 - Math.max(0, share), other = speaks(Math.min(0, share) * along, aside);
            double blocked = other + HOLDS * holds * (1 + heldBefore);
            if (blocked < points) {
                points = blocked;
                misses = other;
                held = holds;
            }
        }
        points = Math.min(MOST, points);
    }

    /** Points for mistakes that are so many times as large as usual. */
    private static double speaks(double one, double other) {
        return ODD * Math.log(1 + (one * one + other * other) / (2 * ODD));
    }

    /**
     * The push that tells most in the time that it takes, or -1 if none of them would tell much more.
     *
     * @param anyway true if even a little is worth it
     */
    int next(Explanation best, Explanation now, boolean anyway) {
        int next = -1;
        double most = 0;
        for (int i = 0; i < PUSHES.length; i++) {
            if (!canDo(i)) continue;
            double tells = tells(i, best, now), quickly = tells / (lasts(i) + BETWEEN) / (1 + AGAIN * used[i]);
            if (tells < WORTH && !anyway || quickly <= most) continue;
            most = quickly;
            next = i;
        }
        return next;
    }

    /** By how many points a push would tell two explanations apart, on average over all that may be true. */
    private double tells(int push, Explanation best, Explanation now) {
        double sum = 0, weights = 0;
        for (int i = 0; i < all.size(); i++) {
            Explanation one = all.get(i);
            if (!one.possible || one.against > best.against + HOPELESS) continue;
            for (int k = 0; k < all.size(); k++) {
                Explanation other = all.get(k);
                if (!other.possible || other.against > best.against + HOPELESS || one.callsFor(now) == other.callsFor(now)) continue;
                double weight = Math.exp(2 * best.against - one.against - other.against);
                score(foretold[push][k], foretold[push][i], 0);
                sum += weight * Math.min(APART, 2 * points);
                weights += weight;
            }
        }
        return weights == 0 ? 0 : sum / weights;
    }
}
