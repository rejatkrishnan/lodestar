package io.github.rejatkrishnan.lodestar.localization;

/**
 * Tells how a robot moves from what no robot can do.
 *
 * <p>When a hub cannot read a sensor, the SDK hands over zeros. They look as if the robot were suddenly back where it
 * started. And a sensor that lost power for a moment starts counting from zero again. Neither may move the robot.
 */
final class JumpCheck {
    enum Step {
        /** The robot may well have moved like this. */
        REAL,
        /** No robot moves like this. Forget the reading. */
        WRONG,
        /** The sensor stays in its new place, so it has started counting again from there. */
        RESTARTED
    }

    /** Quicker than any FTC robot, in inches and radians per second, and some room for noise. */
    private static final double FASTEST = 150, FASTEST_TURN = 20, ROOM = 1, ROOM_TURN = 0.1;

    private static final double CONVINCED_AFTER = 0.1;

    private double a, b, c, turn; // the last odd reading
    private double oddAt = Double.NaN, oddSince;

    /**
     * Judges a reading by how far it is from the last good one: three distances in inches and an angle in radians.
     *
     * @param now the time in seconds
     * @param since when the last good reading was taken
     */
    Step judge(double now, double since, double da, double db, double dc, double dTurn) {
        if (possible(now - since, da, db, dc, dTurn)) {
            oddAt = Double.NaN;
            return Step.REAL;
        }
        boolean stays = !Double.isNaN(oddAt) && possible(now - oddAt, da - a, db - b, dc - c, dTurn - turn);
        if (!stays) oddSince = now;
        a = da;
        b = db;
        c = dc;
        turn = dTurn;
        oddAt = now;
        if (!stays || now - oddSince < CONVINCED_AFTER) return Step.WRONG;
        oddAt = Double.NaN;
        return Step.RESTARTED;
    }

    /** Says that there was no reading at all, so what comes next has nothing to compare with. */
    void nothing() {
        oddAt = Double.NaN;
    }

    private static boolean possible(double seconds, double da, double db, double dc, double dTurn) {
        double most = ROOM + FASTEST * seconds;
        return Math.abs(da) < most && Math.abs(db) < most && Math.abs(dc) < most
                && Math.abs(dTurn) < ROOM_TURN + FASTEST_TURN * seconds;
    }
}
