package io.github.rejatkrishnan.lodestar.control;

/**
 * Notices when something throws the robot back, such as a wall that it drove into. Its wheels push it there again, and it gains some
 * speed until it touches the wall once more. That looks just like a slippery floor.
 */
final class BounceFinder {
    /** So many inches against its push mean that something threw it back. It must get as many farther than before to be free. */
    private static final double THROWN = 0.02;

    /** A robot that moves so fast against its push, in in/s, brakes or turns around. */
    private static final double BRAKES = 3;

    /** With a weaker push than this, in in/s^2, nothing throws it back. Before START, people push it to its place, for example. */
    private static final double PUSHES = 10;

    /** How far the robot is from the farthest place that its pushes have brought it to, as it sees that itself. */
    private double x, y;

    private boolean back;

    void reset() {
        x = y = 0;
        back = false;
    }

    /**
     * Takes in how the robot moved since the last reading.
     *
     * @param ahead inches that way, and {@code left} to its left
     * @param pushX what the motors do to it, forward and {@code pushY} to the left
     * @param c cosine and
     * @param s sine of how far the robot turned the other way
     * @return true if something threw it back, until it gets farther than it was
     */
    boolean listen(double ahead, double left, double pushX, double pushY, double c, double s, double dt) {
        double push = Math.hypot(pushX, pushY), before = x;
        if (push < PUSHES) {
            reset();
            return false;
        }
        x = before * c - y * s + ahead;
        y = before * s + y * c + left;
        double farther = (x * pushX + y * pushY) / push;
        boolean brakes = ahead * pushX + left * pushY < -BRAKES * dt * push;
        if (farther < -THROWN) back = true;
        if (farther > THROWN || brakes) back = false;
        if (brakes || farther > 0 && !back) x = y = 0;
        return back;
    }
}
