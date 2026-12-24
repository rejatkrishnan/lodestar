package io.github.rejatkrishnan.lodestar.control;

/**
 * Notices when the robot shakes, and calms it.
 *
 * <p>A robot that corrects itself more firmly than it can react does too much, has to go back, does too much again, and so it shakes.
 * How firmly is too firmly depends on the robot: how late its motors react, how much its frame gives, how loose its odometry wheels
 * sit. Auto Tune measures most of that. This is for the rest: when the motors go back and forth the way only those of a shaking robot
 * do, the robot corrects itself more gently from then on.
 */
final class ShakeFinder {
    /**
     * A robot shakes when its motors go back and forth by this share of all they can do, so many times in a row, and need between so
     * many seconds for each time.
     */
    private static final double MUCH = 0.6, QUICK = 0.033, SLOW = 0.17;
    private static final int OFTEN = 6;

    /** Then it gets this much gentler, again and again while it still shakes, but never gentler than that. */
    private static final double GENTLER = 0.8, GENTLEST = 0.3;

    /** After about so many seconds without shaking it tries again to be as firm as usual. */
    private static final double TRIES_AGAIN = 30;

    private final Swing[] swings = {new Swing(), new Swing(), new Swing()};
    private double calm = 1;

    /** How firmly the robot should correct itself, compared with the usual. 1 as long as it doesn't shake. */
    double calm() {
        return calm;
    }

    /**
     * Takes in what the motors do.
     *
     * @param ahead what they do in each direction, as a share of all they can do
     */
    void listen(double time, double dt, double ahead, double left, double turning) {
        calm += (1 - calm) * dt / TRIES_AGAIN;
        if (swings[0].shakes(time, ahead) | swings[1].shakes(time, left) | swings[2].shakes(time, turning)) {
            calm = Math.max(GENTLEST, calm * GENTLER);
        }
    }

    /** Counts how often the motors go back and forth in one direction. */
    private static final class Swing {
        private boolean up;
        private double farthest, farthestAt, turnedAt = Double.NaN;
        private int times;

        boolean shakes(double time, double does) {
            if (up ? does >= farthest : does <= farthest) {
                farthest = does;
                farthestAt = time;
                return false;
            }
            if (Math.abs(does - farthest) < MUCH) return false;
            // It goes the other way now, since it was farthest.
            double took = farthestAt - turnedAt;
            times = took > QUICK && took < SLOW ? times + 1 : 0;
            turnedAt = farthestAt;
            up = !up;
            farthest = does;
            farthestAt = time;
            if (times < OFTEN) return false;
            times = OFTEN / 2; // the next time only counts when it goes on
            return true;
        }
    }
}
