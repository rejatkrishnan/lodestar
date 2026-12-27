package io.github.rejatkrishnan.lodestar.localization;

/**
 * Knows when a hub has looked at its encoders, and how surely.
 *
 * <p>A hub answers after about two thousandths of a second, always about the same. Now and then it takes longer, because the robot's app is
 * busy with something else. Nobody knows then whether the hub has looked before that or after it. At 60 inches per second, five
 * thousandths of a second are a third of an inch.
 */
final class ReadTime {
    /** With each reading, it gets used to the time that a hub takes by this share. It does not count for more than twice as long, and this. */
    private static final double LEARNS = 0.05, LONGER = 0.001;

    private double usual = Double.NaN;
    private double at, unsure;

    /** Somebody has asked the hub at the first of these two moments and had its answer at the second one. */
    void read(double asked, double answered) {
        double took = answered - asked;
        if (Double.isNaN(usual)) usual = took;
        unsure = Math.max(0, took - usual) / 2;
        at = asked + unsure;
        usual += LEARNS * (Math.min(took, 2 * usual + LONGER) - usual);
    }

    /** When the hub has looked, in seconds. If it took as long as always, that is when somebody asked it. */
    double at() {
        return at;
    }

    /** That may be wrong by so many seconds. */
    double unsure() {
        return unsure;
    }
}
