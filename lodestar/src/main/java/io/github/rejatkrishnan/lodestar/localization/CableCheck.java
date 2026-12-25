package io.github.rejatkrishnan.lodestar.localization;

/**
 * Notices when somebody has mixed up the encoder cables of the drive motors since Auto Tune. A robot that believed them would run away.
 *
 * <p>Each motor pushes its own wheel, so its encoder has to count the way the motor pushes. And the whole robot has to go where all four
 * push it, ahead and to the side. That is not so while they brake. But then the robot gets slower, and so do its wheels.
 */
final class CableCheck {
    /**
     * Added up is how hard something was pushed, from 0 to 1, times how many inches it went that way. The cables are right once each sum
     * has reached the first number, and mixed up when one of them has fallen as low as the second one.
     */
    private static final double RIGHT = 2, WRONG = -1.5;

    /** A wheel brakes when it rolls slower than this share of its speed so many seconds before. Then the same for the whole robot. */
    private static final double SLOWER = 0.9, BEFORE = 0.03, ROBOT_SLOWER = 0.95, ROBOT_BEFORE = 0.1;

    // The four wheels, then the robot ahead and to the left. None gets above RIGHT, or a robot that has driven ahead for long would
    // notice too late that it slides the wrong way.
    private final double[] sums = new double[6], speeds = new double[6];
    private double robotsSpeed;
    private final boolean[] right = new boolean[6];
    private boolean done, mixedUp;

    /**
     * Adds what has happened since the last call. Wheels come as front left, front right, back left, back right.
     *
     * @param rolled how many inches each wheel has rolled forward, going by the encoders
     * @param powers how hard each motor has pushed it forward meanwhile, from -1 to 1
     * @param seconds since the last call
     */
    void add(double[] rolled, double[] powers, double seconds) {
        if (done || !(seconds > 0)) return;
        double all = 0;
        for (int i = 0; i < 4; i++) all += rolled[i] * rolled[i];
        double speed = Math.sqrt(all / 4) / seconds;
        boolean brakes = speed < ROBOT_SLOWER * robotsSpeed;
        robotsSpeed += Math.min(1, seconds / ROBOT_BEFORE) * (speed - robotsSpeed);
        for (int i = 0; i < 4; i++) add(i, rolled[i], powers[i], seconds, brakes);
        add(4, (rolled[0] + rolled[1] + rolled[2] + rolled[3]) / 4, (powers[0] + powers[1] + powers[2] + powers[3]) / 4, seconds, brakes);
        add(5, (rolled[1] + rolled[2] - rolled[0] - rolled[3]) / 4, (powers[1] + powers[2] - powers[0] - powers[3]) / 4, seconds, brakes);
        done = mixedUp || right[0] && right[1] && right[2] && right[3] && right[4] && right[5];
    }

    private void add(int which, double way, double power, double seconds, boolean robotBrakes) {
        double work = way * power, speed = way / seconds;
        boolean brakes = robotBrakes || Math.abs(speed) < SLOWER * Math.abs(speeds[which]);
        speeds[which] += Math.min(1, seconds / BEFORE) * (speed - speeds[which]);
        if (work < 0 && brakes) return;
        sums[which] = Math.min(RIGHT, sums[which] + work);
        if (sums[which] >= RIGHT) right[which] = true;
        if (sums[which] <= WRONG) mixedUp = true;
    }

    /** True once it is certain that the encoders do not count what their own wheels do. */
    boolean areMixedUp() {
        return mixedUp;
    }
}
