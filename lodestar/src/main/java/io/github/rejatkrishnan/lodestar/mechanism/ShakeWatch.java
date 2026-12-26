package io.github.rejatkrishnan.lodestar.mechanism;

/** Notices a mechanism that shakes: its motor is pushed hard to and fro all the time, although it only has to go to one place. */
final class ShakeWatch {
    private static final double HARD = 0.6; // of all power
    private static final int TIMES = 6; // so often within so many seconds. A move needs one of them, when it begins to brake
    private static final double SECONDS = 1.2;

    private final double[] turnedAt = new double[TIMES];
    private int turned;
    private double way;

    /** It has to go somewhere else now. */
    void begin() {
        turned = 0;
        way = 0;
    }

    /** @return whether it shakes, now that it has got this power */
    boolean shakes(double power, double time) {
        if (Math.abs(power) < HARD || power * way > 0) return false;
        if (way != 0) turnedAt[turned++ % TIMES] = time;
        way = Math.signum(power);
        return turned >= TIMES && time - turnedAt[turned % TIMES] < SECONDS;
    }
}
