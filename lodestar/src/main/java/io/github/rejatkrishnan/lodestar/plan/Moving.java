package io.github.rejatkrishnan.lodestar.plan;

/**
 * Something on the field that cameras see again and again, in inches and inches per second. Either it stays where it is, or it moves.
 *
 * <p>No picture is exact, so whoever goes by the last few of them alone would see things wander about that lie still. This keeps one guess for each,
 * and goes by the one that fits the pictures better.
 */
abstract class Moving {
    /**
     * It moves or stands once that is so much more likely, as a logarithm. That never counts for more than the second number. And one picture never
     * counts for more than the third one, because it can be wrong.
     */
    private static final double SURELY = 2, AT_MOST = 4, ONE_PICTURE = 2;

    public double x, y, vx, vy;
    final Guess stands, goes;
    private double moves; // how much more likely it is that it moves
    private boolean still = true;

    Moving(Guess stands, Guess goes) {
        this.stands = stands;
        this.goes = goes;
    }

    /** It is at a place, give or take so many inches, and may move. */
    void starts(double atX, double atY, double off) {
        stands.starts(atX, atY, off);
        goes.starts(atX, atY, off);
        moves = 0;
        still = true;
        is();
    }

    /** So many seconds pass. */
    void goesOn(double dt) {
        stands.goesOn(dt);
        goes.goesOn(dt);
    }

    /** @param fits how much better the last picture fits to something that moves, as a logarithm */
    void decides(double fits) {
        moves = Math.max(-AT_MOST, Math.min(AT_MOST, moves + Math.max(-ONE_PICTURE, Math.min(ONE_PICTURE, fits))));
        if (Math.abs(moves) > SURELY) still = moves < 0;
        if (moves == AT_MOST) {
            // It isn't where it was thought to stand. Perhaps it stops just now.
            stands.stopsAt(goes);
            moves = SURELY;
        }
        is();
    }

    /** Goes by the guess that fits better. */
    void is() {
        Guess g = still ? stands : goes;
        x = g.x;
        y = g.y;
        vx = g.vx;
        vy = g.vy;
    }

    /** Whether it stands, as far as anybody can tell. */
    boolean still() {
        return still;
    }

    /** Whether it has been seen for so long that it surely stands. */
    boolean surelyStands() {
        return still && moves < -SURELY;
    }
}
