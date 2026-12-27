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
 */
final class MotorOrder {
    /** Which wheels are on the right side and which ones are in front, and the pairs across from each other. */
    private static final double[][] PAIRS = {{-1, 1, -1, 1}, {1, 1, -1, -1}, {1, -1, -1, 1}};
    private static final int SIDE = 0, END = 1;

    /** Two pairs have to differ by at least so many inches for each radian. Another way to pair them may only show this share of it. */
    private static final double CLEAR = 1.5, SHARE = 0.6;

    private final double[] ahead = new double[4], aside = new double[4]; // how far the odometry wheels rolled for each radian

    /**
     * One motor has turned its wheel alone.
     *
     * @param forward how far the forward odometry wheel rolled meanwhile, whichever way it counts, in inches
     * @param strafe the same for the strafe wheel
     * @param angle how far the robot turned, in radians
     */
    void turned(int motor, double forward, double strafe, double angle) {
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

    private static int moved(int[] order) {
        int moved = 0;
        for (int wheel = 0; wheel < 4; wheel++) if (order[wheel] != wheel) moved++;
        return moved;
    }

    /** Which motors belong together, going by one odometry wheel, or -1 if that isn't clear. */
    private static int pairs(double[] rolled) {
        double[] differ = new double[PAIRS.length];
        int best = 0;
        for (int k = 0; k < PAIRS.length; k++) {
            for (int motor = 0; motor < 4; motor++) differ[k] += rolled[motor] * PAIRS[k][motor] / 2;
            differ[k] = Math.abs(differ[k]);
            if (differ[k] > differ[best]) best = k;
        }
        for (int k = 0; k < PAIRS.length; k++) if (k != best && !(differ[k] < SHARE * differ[best])) return -1;
        return differ[best] > CLEAR ? best : -1;
    }
}
