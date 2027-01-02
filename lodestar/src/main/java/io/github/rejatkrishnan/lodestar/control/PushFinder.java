package io.github.rejatkrishnan.lodestar.control;

/**
 * Notices when something pushes a robot with plain wheels to the side, like a wall at one of its corners.
 *
 * <p>Such a robot can't go to the side by itself. But when it turns, its weight wants to stay where it is. On a slippery floor, the axle
 * of its wheels slides away then, and the robot turns around its weight instead. So it slides to that side only, and no further than the
 * weight would have moved, or a bend would have thrown it. What slides further than that, or to the other side, is pushed by something.
 */
final class PushFinder {
    /** So many inches further than it could slide by itself mean that something pushes it, and so many more for each radian of a turn. */
    private static final double FURTHER = 0.06, EACH_RADIAN = 0.3;

    /**
     * It begins to count anew when the robot turns slower than this, in rad/s, or when it turns slower than the second number and slides to
     * the side slower than the third one, in in/s.
     */
    private static final double STANDS = 0.1, HARDLY_TURNS = 0.5, SLIDES = 2;

    /**
     * It also does when something has stopped the turn: a robot that turned faster than this, in rad/s, only keeps less than this share of
     * it from one reading to the next. Then what it knew until then is what counts.
     */
    private static final double TURNED = 1, KEEPS = 0.6;

    /** What it slides within so many seconds after a hit comes from that. Then its tires brake it with this share of what they hold. */
    private static final double HITS = 0.04, TIRES_BRAKE = 0.4;

    /** A robot that something has just thrown to the side faster than this, in in/s, can't feel anything else. */
    private static final double THROWN = 20;

    private final DriveModel model;

    /** How far its axle has slid to the left, in inches, and how far it has turned in the meantime. */
    private double slid, turned;

    /** How fast and how far to the right the bend would have thrown it by now on a floor without any grip. */
    private double throwsOut, outside;

    /** How fast it may still slide to the side only because something has hit it, and how much too far it had slid until that was over. */
    private double thrown, leftOver;

    private double turnsBefore, sinceStopped = 1e9, to;
    private boolean begins, pushed;

    PushFinder(DriveModel model) {
        this.model = model;
    }

    /**
     * Says how fast the robot slides to the side. This comes before {@link #turns}.
     *
     * @param sinceHit so many seconds ago something has hit it
     * @param floor how much grip the floor has, compared with the usual one
     */
    void slides(double speed, double sinceHit, double floor, double dt) {
        thrown = Math.max(sinceHit < HITS ? Math.abs(speed) : 0, thrown - TIRES_BRAKE * model.maxAccelY * floor * dt);
    }

    /**
     * Takes in how it has moved since the last reading.
     *
     * @param rolls how fast it drives ahead, {@code slides} how fast its axle slides to the left, and {@code moved} how many inches
     * @param turns how fast it turns
     */
    void turns(double rolls, double slides, double moved, double turns, double dt) {
        double was = Math.abs(turnsBefore), is = Math.abs(turns);
        boolean stopped = is < KEEPS * was && was > Math.max(TURNED, is + 2 * model.maxAccelW * dt);
        sinceStopped = stopped ? 0 : sinceStopped + dt;
        turnsBefore = turns;
        begins = is < STANDS || turns * turned < 0 || stopped || is < HARDLY_TURNS && Math.abs(slides) < SLIDES;
        if (begins) {
            slid = turned = throwsOut = outside = leftOver = to = 0;
            pushed = false;
            return;
        }
        slid += moved;
        turned += turns * dt;
        throwsOut += rolls * turns * dt;
        outside += throwsOut * dt;
        double weight = model.swings * turned;
        double right = Math.max(0, weight) + Math.max(0, outside), left = Math.max(0, -weight) + Math.max(0, -outside);
        double further = Math.max(slid - left, -slid - right) - EACH_RADIAN * Math.abs(turned), way = slid - left > -slid - right ? 1 : -1;
        if (thrown > 0) leftOver = further;
        to = further > FURTHER + Math.max(0, leftOver) && slides * way > SLIDES ? way : 0;
        pushed = further > FURTHER;
    }

    /** Whether it began to count anew with the last reading. What the robot knows about the floor now is not wrong yet. */
    boolean begins() {
        return begins;
    }

    /** Whether the robot has slid to the side further than it could by itself. Then it says nothing about the floor. */
    boolean isPushed() {
        return pushed;
    }

    /** 1 while something at its side pushes the robot to its left, -1 to its right, and 0 if nothing does. */
    double to() {
        return to;
    }

    /** Whether it still slides to the side because something has hit it. */
    boolean isThrown() {
        return thrown > THROWN;
    }

    /** How many seconds ago one of its corners has hit something in the middle of a turn. */
    double sinceStopped() {
        return sinceStopped;
    }
}
