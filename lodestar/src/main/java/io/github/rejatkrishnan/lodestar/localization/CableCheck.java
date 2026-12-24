package io.github.rejatkrishnan.lodestar.localization;

/**
 * Notices when somebody has mixed up the encoder cables of the drive motors since Auto Tune. A robot that believed them would run away.
 *
 * <p>Each motor pushes its own wheel, so its encoder has to count the way the motor pushes. And the whole robot has to go where all four
 * push it, ahead and to the side. That is not so at every moment, because a motor that brakes pushes against the way its wheel rolls. But
 * to brake a wheel it first has to roll, and that takes more of a push.
 */
final class CableCheck {
    /**
     * Added up is how hard something was pushed, from 0 to 1, times how many inches it went that way. The cables are right once each sum
     * has reached the first number, and mixed up when one of them has fallen as low as the second one.
     */
    private static final double RIGHT = 2, WRONG = -2.5;

    // The four wheels, then the robot ahead and to the left. None gets above RIGHT, or a robot that has driven ahead for long would
    // notice too late that it slides the wrong way.
    private final double[] sums = new double[6];
    private final boolean[] right = new boolean[6];
    private boolean done, mixedUp;

    /**
     * Adds what has happened since the last call. Wheels come as front left, front right, back left, back right.
     *
     * @param rolled how many inches each wheel has rolled forward, going by the encoders
     * @param powers how hard each motor has pushed it forward meanwhile, from -1 to 1
     */
    void add(double[] rolled, double[] powers) {
        if (done) return;
        for (int i = 0; i < 4; i++) add(i, rolled[i] * powers[i]);
        add(4, (rolled[0] + rolled[1] + rolled[2] + rolled[3]) / 4 * (powers[0] + powers[1] + powers[2] + powers[3]) / 4);
        add(5, (rolled[1] + rolled[2] - rolled[0] - rolled[3]) / 4 * (powers[1] + powers[2] - powers[0] - powers[3]) / 4);
        done = mixedUp || right[0] && right[1] && right[2] && right[3] && right[4] && right[5];
    }

    private void add(int which, double work) {
        sums[which] = Math.min(RIGHT, sums[which] + work);
        if (sums[which] >= RIGHT) right[which] = true;
        if (sums[which] <= WRONG) mixedUp = true;
    }

    /** True once it is certain that the encoders do not count what their own wheels do. */
    boolean areMixedUp() {
        return mixedUp;
    }
}
