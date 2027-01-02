package io.github.rejatkrishnan.lodestar.control;

/**
 * Finds out whether something is in the robot's way, and how hard the robot should push then.
 *
 * <p>A path can run an inch too close to a wall, or a bit of the field stands where nobody expects it. A robot that pushes against
 * that with all its strength rubs along it so hard that it gets stuck, and it can't turn. So it only leans on it, and pushes harder
 * again as soon as it gets closer.
 *
 * <p>Wheels that slip look much like a wall at first: the robot pushes, and it gains no speed. So when it is in doubt, it pushes
 * gently for a moment. Wheels that slipped hold again then, and the robot moves. When it still doesn't, something is in its way.
 *
 * <p>A robot with plain wheels also has one of these for its turns, because a wall may be in the way of one of its corners.
 */
final class WallFinder {
    /**
     * A robot has no doubts while it is less than so many inches away from its place. If it has worked there for a while and still can't
     * rest, that is the second number. Closer than the third one, it is there.
     */
    private static final double AWAY = 0.25, AWAY_LATER = 0.1, THERE = 0.04;

    /**
     * A push works when the robot gains at least this share of the speed that it asked for within about the last so many seconds. When
     * it gets closer faster than the third number, in in/s, nothing can be in its way. It may just not get any faster.
     */
    private static final double WORKS = 0.4, LATELY = 0.15, FAST = 8;

    /** It is in doubt after so many seconds of pushing in vain with all its strength, or later when it pushes with less. */
    private static final double IN_VAIN = 0.15;

    /** Then it pushes with this share of its strength, for so many seconds. */
    private static final double GENTLY = 0.45, TRIES = 0.15;

    /** When something is in the way, it leans on it with this share of its strength. So many inches further away, it tries again. */
    private static final double LEANS = 0.15, FURTHER = 1.5;

    /** A robot that loses so much speed between two readings, in in/s, was hit or has just hit something. Its wheels are fine. */
    private static final double HIT = 8;

    /** In a bend that takes more than this share of its grip, it goes wide as soon as its wheels slip a little. That is no wall. */
    private static final double BENDS = 0.15;

    /** It slides along something the way it went over its last so many inches. */
    private static final double SLID = 0.15;

    /** A turn by one radian moves the corners of a robot by about so many inches. */
    static final double CORNERS = 10;

    private final MotionObserver observer;
    private final double most, mostTurn; // how hard the wheels can push in every direction, and a corner when they turn the robot, in in/s^2

    private double speed, wayX, wayY; // how fast it moved to its place at the last reading, and which way that was
    private double wanted, gained, inVain; // speed that it asked for lately, speed that it gained, and seconds of pushing in vain
    private double trying; // for how many seconds it has pushed gently, NaN when it does not
    private double leansFrom, began; // how far from its place something holds it, NaN if nothing does, and where that began
    private double fromX, fromY; // a place that it slid away from

    /** 0 when the robot has just come to its place. It grows to 1 while it works there for another second. */
    double patience;

    /** False when the numbers of the robot are only a guess, see {@link PathFollower#goesByGuesses}. */
    boolean looks = true;

    /** Which way the robot slides along what is in its way, on the field. Together they are 1 long, or 0 while that is not known. */
    double slidesX, slidesY;

    WallFinder(DriveModel model, MotionObserver observer) {
        this.observer = observer;
        most = model.plain ? model.maxAccelX : Math.min(model.maxAccelX, model.maxAccelY);
        mostTurn = CORNERS * model.maxAccelW;
        reset();
    }

    /** Starts again, for a new path. */
    void reset() {
        speed = Double.NaN;
        wayX = wayY = patience = 0;
        forget();
    }

    private void forget() {
        trying = leansFrom = fromX = Double.NaN;
        slidesX = slidesY = 0;
        wanted = gained = inVain = 0;
    }

    /** True when nothing is in the way, as far as it knows. */
    boolean isFree() {
        return Double.isNaN(trying) && Double.isNaN(leansFrom);
    }

    /** True while the robot pushes gently to find out whether something is in its way. */
    boolean isTrying() {
        return !Double.isNaN(trying);
    }

    /** True when something is in its way. */
    boolean leans() {
        return !Double.isNaN(leansFrom);
    }

    /**
     * How much of its strength the robot should use to get to its place, at most.
     *
     * @param off how far away its place is, in inches
     * @param ux which way that is, as the robot sees it, {@code uy} to its left
     * @param bend how hard it pushes that way only to follow a bend, in in/s^2
     * @param fits how much of what it wanted its wheels could do the last time
     */
    double strength(double off, double ux, double uy, double bend, double fits, double dt) {
        double strength = judge(off, ux, uy, observer.moves(ux, uy), observer.pushes(ux, uy) - bend, bend > BENDS * most, most, fits, dt);
        slide();
        return strength;
    }

    /**
     * The same for turning, on the spot or while it drives: a corner may be at a wall.
     *
     * @param off how far it has to turn, in radians
     * @param way 1 to the left, -1 to the right
     */
    double strengthToTurn(double off, double way, double fits, double dt) {
        double moves = CORNERS * way * observer.turns(), push = CORNERS * way * observer.pushesToTurn();
        return judge(CORNERS * off, way, 0, moves, push, false, mostTurn, fits, dt);
    }

    /** Finds out which way it slides. A wall that it hits at an angle would hold it if it went on pushing into that. */
    private void slide() {
        if (!leans() || Double.isNaN(fromX)) {
            fromX = leans() ? observer.px : Double.NaN;
            fromY = observer.py;
            slidesX = slidesY = 0;
            return;
        }
        double x = observer.px - fromX, y = observer.py - fromY, far = Math.hypot(x, y);
        if (far < SLID) return;
        slidesX = x / far;
        slidesY = y / far;
        fromX = observer.px - SLID * slidesX;
        fromY = observer.py - SLID * slidesY;
    }

    private double judge(double off, double ux, double uy, double moves, double push, boolean bends, double most, double fits, double dt) {
        if (!looks) return 1;
        double gains = Double.isNaN(speed) ? 0 : moves - speed;
        boolean passed = ux * wayX + uy * wayY < 0;
        speed = moves;
        wayX = ux;
        wayY = uy;
        if (passed || bends || off < (isFree() ? AWAY - patience * (AWAY - AWAY_LATER) : THERE)) {
            forget();
            return 1;
        }
        double fade = Math.exp(-dt / LATELY);
        if (gains < -HIT) {
            wanted = gained = inVain = 0;
            if (!isTrying()) leansFrom = Double.NaN;
        } else {
            wanted = fade * wanted + push * dt;
            gained = fade * gained + gains;
        }
        boolean works = moves > FAST || gained > WORKS * wanted;
        if (isTrying()) {
            trying += dt;
            if (trying > TRIES) {
                trying = Double.NaN;
                inVain = 0;
                leansFrom = works ? Double.NaN : off;
                began = off;
            }
        } else {
            if (works) inVain = 0;
            else inVain += Math.max(0, Math.min(1, push / (Math.max(0.05, fits) * most)) - LEANS) * dt;
            if (leans() ? off > began + FURTHER : inVain > IN_VAIN) {
                trying = wanted = gained = inVain = 0;
            } else if (inVain > IN_VAIN) {
                leansFrom = off; // it pushed harder again, and that was in vain, too
                inVain = 0;
            }
        }
        if (isFree()) return 1;
        observer.blocked();
        if (isTrying()) return GENTLY;
        leansFrom = Math.max(leansFrom, off);
        double strength = LEANS + leansFrom - off;
        if (strength < 1) return strength;
        leansFrom = Double.NaN;
        return 1;
    }
}
