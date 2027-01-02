package io.github.rejatkrishnan.lodestar.control;

/**
 * Notices when something hits the robot. Its speed then changes at once, by much more than its motors could do, and it stays that way.
 * That is how this tells a hit from a single wrong reading of a sensor.
 */
final class Hits {
    /** A hit changes the speed by at least so many in/s or rad/s more than the motors can. */
    private static final double LEAST = 10, LEAST_TURN = 0.7;

    /** How the speed has changed from one reading to the next, and the motors can't explain it. The newest one first. */
    private final double[][] jumps = new double[3][3];

    private double since = 1e9;

    void reset() {
        for (double[] jump : jumps) jump[0] = jump[1] = jump[2] = 0;
    }

    /** How many seconds ago something has hit the robot. */
    double since() {
        return since;
    }

    /**
     * Takes in a reading.
     *
     * @param x so many inches per second it drives faster than the last reading and the motors can explain, ahead
     * @param y to the left, and
     * @param w so many radians per second it turns faster
     * @param c cosine and
     * @param s sine of how far the robot has turned the other way since the last reading
     * @param dt seconds since the last reading
     * @param most so many inches per second don't count, because nobody knows the motors and the clock better than that, and
     * @param mostTurn so many radians per second
     */
    void listen(double x, double y, double w, double c, double s, double dt, double most, double mostTurn) {
        double[] now = jumps[2], last = jumps[0], before = jumps[1];
        jumps[2] = before;
        jumps[1] = last;
        jumps[0] = now;
        now[0] = x;
        now[1] = y;
        now[2] = w;
        for (int i = 1; i < 3; i++) {
            double[] jump = jumps[i];
            double ahead = jump[0] * c - jump[1] * s;
            jump[1] = jump[0] * s + jump[1] * c;
            jump[0] = ahead;
        }
        // Both of the last two readings are far from both of the two before.
        boolean drives = true, turns = true;
        for (int with = 0; with < 4; with++) {
            double a = with & 1, b = with >> 1;
            drives &= Math.hypot(last[0] + a * now[0] + b * before[0], last[1] + a * now[1] + b * before[1]) > LEAST + most;
            turns &= Math.abs(last[2] + a * now[2] + b * before[2]) > LEAST_TURN + mostTurn;
        }
        since = drives || turns ? 0 : since + dt;
    }
}
