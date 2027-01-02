package io.github.rejatkrishnan.lodestar.tuning;

/**
 * Finds out which drive motor turns which wheel, for a team that has written the four names in another order.
 *
 * <p>While one wheel pushes alone, the robot turns, and it also moves a little. Say it turns counter-clockwise. Then a wheel on the right
 * side pushes it ahead, and one on the left side pushes it back. A wheel in front pushes it to the left, and one at the back to the right.
 * Odometry wheels measure that. They also roll because the robot turns, but by as much for each of the four motors.
 *
 * <p>At this moment nobody knows yet which way the odometry wheels count. So this can't tell left from right, nor the front from the back.
 * Of the four orders that are left, it takes the one with the fewest changes. Then the robot has to drive a little, and somebody has to say
 * which way it went, see {@link Question#whichWay}.
 *
 * <p>With plain wheels, nothing ever pushes the robot to the side. But the two wheels on the same side push it alike, so it can tell which
 * ones these are. Which one is in front doesn't matter then. If there are no odometry wheels, the encoders of the motors say it: the other
 * wheel on the same side rolls along.
 */
final class MotorOrder {
    /** With plain wheels only the sides matter. So for each way to pair the motors, this is the order with the fewest changes. */
    private static final int[][] SIDES = {{0, 1, 2, 3}, {0, 2, 1, 3}, {0, 1, 3, 2}};

    /** Which wheels are on the right side and which ones are in front, and the pairs across from each other. */
    private static final double[][] PAIRS = {{-1, 1, -1, 1}, {1, 1, -1, -1}, {1, -1, -1, 1}};
    private static final int SIDE = 0, END = 1;

    /** Two pairs have to differ by at least so many inches for each radian. Another way to pair them may only show this share of it. */
    private static final double CLEAR = 1.5, SHARE = 0.6;

    /** A wheel that rolls along turns at least this share of what it turns when it pushes itself. */
    private static final double ROLLS_ALONG = 0.05;

    private final double[] ahead = new double[4], aside = new double[4]; // how far the odometry wheels rolled for each radian
    private final double[] angles = new double[4];

    /**
     * One motor has turned its wheel alone.
     *
     * @param forward how far the forward odometry wheel rolled meanwhile, whichever way it counts, in inches
     * @param strafe the same for the strafe wheel
     * @param angle how far the robot turned, in radians
     */
    void turned(int motor, double forward, double strafe, double angle) {
        angles[motor] = angle;
        ahead[motor] = forward / angle;
        aside[motor] = strafe / angle;
    }

    /**
     * Which motor turns which wheel, once each of them has turned alone.
     *
     * @return for each wheel the motor that turns it, or null if their names fit, or if it isn't clear
     */
    int[] find() {
        int sides = pairs(ahead), ends = pairs(aside);
        if (sides < 0 || ends < 0 || sides == ends || sides == SIDE && ends == END) return null;
        int[] best = null;
        for (int right = 1; right >= -1; right -= 2) {
            for (int front = 1; front >= -1; front -= 2) {
                int[] order = new int[4];
                for (int motor = 0; motor < 4; motor++) {
                    order[(front * PAIRS[ends][motor] > 0 ? 0 : 2) + (right * PAIRS[sides][motor] > 0 ? 1 : 0)] = motor;
                }
                if (best == null || moved(order) < moved(best)) best = order;
            }
        }
        return best;
    }

    /**
     * The same for a robot with plain wheels: it only finds out which two motors are on the same side. Somebody has to say which side is the left
     * one, and which of the two is in front makes no difference.
     *
     * @param counted how far each encoder counted while each motor turned (the motor first), or null if the robot has odometry wheels
     */
    int[] findSides(double[][] counted) {
        for (int i = 0; counted != null && i < 4; i++) {
            for (int k = 0; k < 4; k++) if (Math.abs(counted[i][i]) < 0.5 * Math.abs(counted[i][k])) return null; // are the encoders mixed up?
        }
        double[] fits = new double[PAIRS.length];
        for (int k = 0; k < PAIRS.length; k++) fits[k] = counted == null ? Math.hypot(differ(ahead, k), differ(aside, k)) : together(counted, k);
        int best = clearest(fits);
        return best > 0 && fits[best] > (counted == null ? CLEAR : ROLLS_ALONG) ? SIDES[best].clone() : null;
    }

    /**
     * While a motor turns the robot, the other wheel on its side rolls along as if it had done that itself, only not as far, because wheels that
     * push also slip. Those on the other side stand still or roll against that. So this is the highest if the motors of these pairs are on the same
     * side, up to 1, and otherwise 0 or less.
     */
    private double together(double[][] counted, int pairs) {
        double sum = 0;
        for (int i = 0; i < 4; i++) {
            for (int k = 0; k < 4; k++) {
                if (k != i && PAIRS[pairs][k] == PAIRS[pairs][i]) sum += counted[i][k] / angles[i] / (counted[k][k] / angles[k]) / 4;
            }
        }
        return sum;
    }

    private static int moved(int[] order) {
        int moved = 0;
        for (int wheel = 0; wheel < 4; wheel++) if (order[wheel] != wheel) moved++;
        return moved;
    }

    /** Which motors belong together, going by one odometry wheel, or -1 if that isn't clear. */
    private static int pairs(double[] rolled) {
        double[] differ = new double[PAIRS.length];
        for (int k = 0; k < PAIRS.length; k++) differ[k] = Math.abs(differ(rolled, k));
        int best = clearest(differ);
        return best >= 0 && differ[best] > CLEAR ? best : -1;
    }

    /** How much further the odometry wheel rolled for one half of these pairs than for the other one. */
    private static double differ(double[] rolled, int pairs) {
        double differs = 0;
        for (int motor = 0; motor < 4; motor++) differs += rolled[motor] * PAIRS[pairs][motor] / 2;
        return differs;
    }

    /** The way to pair them that stands out from the others, or -1 if there is none. */
    private static int clearest(double[] much) {
        int best = 0;
        for (int k = 1; k < much.length; k++) if (much[k] > much[best]) best = k;
        for (int k = 0; k < much.length; k++) if (k != best && !(much[k] < SHARE * much[best])) return -1;
        return best;
    }
}
