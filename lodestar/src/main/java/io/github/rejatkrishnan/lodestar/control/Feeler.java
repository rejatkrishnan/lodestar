package io.github.rejatkrishnan.lodestar.control;

/**
 * What a robot with plain wheels feels while it follows its path: whether a wall is at one of its front corners, and whether something has
 * stopped it.
 *
 * <p>All it knows is how it moves. What its motors can't explain is pushed by something else. A wall holds the robot back, and turns it away
 * or pushes its wheels aside. But wheels that slip look much like something that holds the robot, and so do four rubber wheels that rub over
 * the floor in a bend, or another robot that shoves it.
 */
final class Feeler {
    /**
     * Something holds the robot if it pushes it back harder than this, in in/s^2. Four rubber wheels rub so much in a bend that it takes the
     * second number. At a wall that it already knows of, this share of it is enough.
     */
    private static final double HOLDS = 30, HOLDS_IF_SCRAPES = 60, KNOWN = 1 / 3.0;

    /**
     * Wheels that slip look like that, too, but only if they have pushed harder than with the first share of their strength just now. Then
     * up to the second share of that push may be missing. A push counts less and less over so many seconds.
     */
    private static final double GENTLY = 0.25, SLIPS = 0.7, FORGETS = 0.5;

    /**
     * It never seems to be pushed harder than {@link MotionObserver#mostPush}, and never turned harder than {@link MotionObserver#mostTurn}.
     * So this share of those is always enough.
     */
    private static final double ALMOST = 0.95;

    /** What holds it now has to be this share of the most that has held it lately, which fades within about so many seconds. */
    private static final double AS_HARD = 0.7, FADES = 1;

    /**
     * Its tires slip when it slides to the outside of a bend faster than the first number, in in/s, until it is slower than the second one.
     * When that goes on for so many seconds, they are the reason, and not a wall.
     */
    private static final double OUTWARD = 2, NOT_OUTWARD = 1, SLIPS_FOR = 0.2;

    /** From the middle of most robots to their front, or to their back, in inches. */
    private static final double HALF_LENGTH = 8;

    /**
     * A wall turns the robot if the corner that touches it is further ahead of its wheels than the first number, in inches. If that is less
     * than the second one, the wall pushes its wheels aside instead.
     */
    private static final double FAR_AHEAD = 6, HARDLY_AHEAD = 5;

    /** A wall turns it if it pushes harder against its turn than this, in rad/s^2, and pushes it aside if it slides faster than so many in/s. */
    private static final double TURNS = 1, SLIDES = 1.5;

    /** If more than this share of the most that can hold back a turn does so, the robot touches the wall with the corner behind. */
    private static final double BEHIND = 0.5;

    /** So many inches before the end of its path, something that holds back its turn on the spot has stopped the robot, too. */
    private static final double ENDS = 6;

    /** But only if it turns slower than this, in rad/s, and if it has slid to the side slower than so many in/s for so many seconds. */
    private static final double HARDLY_TURNS = 0.5, CALM_FOR = 0.1;

    /** A robot that slides to the side faster than this, in in/s, was shoved. What its tires do then looks like something that holds its turn. */
    static final double CALM = 8;

    /** With less grip than this share of the usual, it turns slowly enough anyway, and that looks like something that holds its turn. */
    static final double GRIPS = 0.7;

    /** It stands when it rolls slower than this, in in/s, and turns slower than this, in rad/s. It rolls when it is twice as fast. */
    private static final double STANDS = 5, STANDS_TURNED = 1.5;

    /** It gets on again when it is faster than this, in in/s, after nothing has held it for so many seconds. */
    private static final double ROLLS_AGAIN = 20, FREE_FOR = 0.1;

    /**
     * What has stopped it counts for the first number of seconds. On a slippery floor it is the second one, because wheels that slip look as
     * if something held the robot. And it only counts within so many inches beside its path.
     */
    private static final double STOPPED = 1, STOPPED_ON_ICE = 0.3, BESIDE = 15;

    /** What holds a robot counts for so many seconds, even if it doesn't feel it any more. If it stands for so many because of that, it is stuck. */
    private static final double HELD = 0.3, STUCK = 0.1;

    /** It is stuck, too, if it only creeps on slower than this for so many seconds while something holds it, in in/s. */
    private static final double CREEPS = 12, CREEPS_FOR = 0.2;

    private final DriveModel model;
    private final MotionObserver observer;
    private final Touch touch;

    private double pushed; // how hard its wheels have pushed just now
    private double heldMost; // how hard something has held it lately
    private double slidesOut; // for so many seconds it has slid to the outside of a bend
    private double calmFor; // for so many seconds it has not slid to the side
    private double sinceHeld = Double.MAX_VALUE; // so many seconds ago something has held it
    private double standsFor, creepsFor; // for so many seconds it has stood because of that, or hardly got on
    private boolean isSlippery; // the floor, as far as it knows
    private boolean hasRolled, rollsAgain; // since it is on this part of its path, and since something has stopped it there

    /** @param touch gets what the robot finds out about a wall */
    Feeler(DriveModel model, MotionObserver observer, Touch touch) {
        this.model = model;
        this.observer = observer;
        this.touch = touch;
    }

    /** A new path begins. */
    void begins() {
        sinceHeld = Double.MAX_VALUE;
    }

    /** What it has felt before fades. Say this in every loop, also while the robot isn't on a path. */
    void fades(double dt) {
        pushed = Math.max(Math.abs(observer.pushes(1, 0)), pushed - dt * model.maxAccelX / FORGETS);
        heldMost *= Math.exp(-dt / FADES);
        sinceHeld += dt;
    }

    /** It is on its path now, or on the next part of it. What has stopped it before doesn't count any more. */
    void isOnPath() {
        hasRolled = rollsAgain = false;
        standsFor = creepsFor = 0;
    }

    /**
     * Takes in how the robot moves now.
     *
     * @param way 1 if it drives ahead, or -1
     * @param turnWay 1 if it wants to turn to the left now, or -1
     * @param onTheSpot whether it wants to turn on the spot before it drives on
     * @param beside how many inches it is beside its path, and {@code remaining} how many of them are left
     * @param grips how much grip it counts on, compared with the usual floor
     * @return true if a wall turns the robot away. Then it gives in, or it would only push its corner into that
     */
    boolean feels(double way, double turnWay, boolean onTheSpot, double beside, double remaining, double grips, double dt) {
        double rolls = observer.pvx - observer.pw * model.pivotLeft, slides = observer.pvy + observer.pw * model.pivotForward;
        double turned = observer.disturbanceTurn(), against = turned * turnWay, held = -way * observer.disturbanceX();
        double ahead = HALF_LENGTH - way * model.pivotForward; // so far ahead of its wheels is the corner that goes first
        boolean near = ahead < HARDLY_AHEAD, known = near ? touch.side() * slides < 0 : touch.side() * way * turnWay > 0;

        double most = ALMOST * observer.mostPush(), least = model.scrapes ? HOLDS_IF_SCRAPES : HOLDS;
        double enough = known || pushed < GENTLY * model.maxAccelX ? least : Math.max(least, SLIPS * pushed);
        heldMost = Math.max(held, heldMost);
        stops(held > Math.min(most, enough), rolls, slides, against, onTheSpot, beside, remaining, grips, dt);

        double outside = -Math.signum(rolls * observer.pw) * slides;
        slidesOut = outside > (slidesOut > 0 ? NOT_OUTWARD : OUTWARD) ? slidesOut + dt : 0;
        if (model.scrapes) return false; // they rub so much in a bend that nobody can tell that from a wall
        boolean holds = held > Math.min(most, known ? KNOWN * least : enough) && !observer.aside().isThrown()
                && (known || held > AS_HARD * heldMost && slidesOut < SLIPS_FOR);
        // A wall at one of its corners pushes its wheels aside, and further than they could slide by themselves on ice.
        if (!holds && !(observer.aside().to() * (near ? slides : turned * way) > 0)) return false;
        if (near) {
            if (Math.abs(slides) <= SLIDES || Math.abs(rolls) <= STANDS) return false;
            // If the wall holds it back while it turns away from there, its corner behind touches that. This one goes elsewhere than the wall leads.
            boolean behind = turnWay * way * slides > 0 && against < -BEHIND * observer.mostTurn();
            if (!behind) feelsWall(slides < 0 ? 1 : -1, way, ahead, rolls, slides, dt);
            observer.touchesWall();
            return false;
        }
        if (ahead <= FAR_AHEAD || against >= -TURNS) return false;
        feelsWall(turned * way > 0 ? -1 : 1, way, ahead, rolls, 0, dt);
        observer.touchesWall();
        return true;
    }

    private void feelsWall(int to, double way, double ahead, double rolls, double slides, double dt) {
        // When it is held less and less, its corner leaves the wall. Then where that goes says nothing about where the wall leads.
        boolean leaves = -way * observer.disturbanceX() < AS_HARD * heldMost;
        touch.feels(to, way, ahead, observer.px, observer.py, observer.pHeading, rolls, slides, observer.pw, leaves ? 0 : dt);
    }

    /** Finds out whether something keeps the robot from getting on. */
    private void stops(boolean isHeld, double rolls, double slides, double against, boolean onTheSpot, double beside, double remaining,
            double grips, double dt) {
        calmFor = Math.abs(slides) < CALM ? calmFor + dt : 0;
        isSlippery = grips < GRIPS;
        boolean cantTurn = onTheSpot && calmFor > CALM_FOR && remaining < ENDS && !isSlippery
                && against < -ALMOST * observer.mostTurn() && Math.abs(observer.pw) < HARDLY_TURNS;
        if (isHeld || cantTurn) sinceHeld = 0;
        hasRolled |= Math.abs(rolls) > 2 * STANDS;
        double since = Math.min(sinceHeld, observer.sinceStopped());
        rollsAgain = since > FREE_FOR && (rollsAgain || Math.abs(rolls) > ROLLS_AGAIN);
        boolean stands = hasRolled && Math.abs(rolls) < STANDS && Math.abs(observer.pw) < STANDS_TURNED;
        // While it turns on the spot, it stands because it wants to. Then only what holds it right now counts, unless it is nearly there.
        boolean wantsTo = onTheSpot && (remaining > ENDS || Math.abs(beside) > BESIDE);
        standsFor = stands && (wantsTo ? sinceHeld < 2 * dt : since < HELD) ? standsFor + dt : 0;
        boolean creeps = hasRolled && isHeld && !onTheSpot && !isSlippery && Math.abs(rolls) < CREEPS && Math.abs(observer.pw) < STANDS_TURNED;
        creepsFor = creeps ? creepsFor + dt : 0;
    }

    /** Whether something has stopped the robot just now, and it hasn't got away from that since then. */
    boolean isStopped(double beside) {
        return hasRolled && !rollsAgain && Math.min(sinceHeld, observer.sinceStopped()) < counts() && Math.abs(beside) < BESIDE;
    }

    private double counts() {
        return isSlippery ? STOPPED_ON_ICE : STOPPED;
    }

    /** The same, but only if that has also held it, as a wall does. Another robot may only have shoved it. */
    boolean isStoppedAndHeld(double beside) {
        return isStopped(beside) && sinceHeld < counts();
    }

    /** Whether something has held it until just now. */
    boolean isHeld() {
        return sinceHeld < HELD;
    }

    /**
     * Whether something holds back its turn on the spot with all its might, and pushes the robot away.
     *
     * @param turn how far it still has to turn, in radians, positive to the left
     * @param grips how much grip it counts on, compared with the usual floor
     */
    boolean isPushedAway(double turn, double grips) {
        double turned = observer.disturbanceTurn();
        return grips >= GRIPS && turned * turn < 0 && Math.abs(turned) > ALMOST * observer.mostTurn()
                && Math.abs(observer.disturbanceX()) > ALMOST * observer.mostPush();
    }

    /** Whether it stands because something keeps it from getting on, or hardly gets on. */
    boolean isStuck() {
        return standsFor > STUCK || creepsFor > CREEPS_FOR;
    }
}
