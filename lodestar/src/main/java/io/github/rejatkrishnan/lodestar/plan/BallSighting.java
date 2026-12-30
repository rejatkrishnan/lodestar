package io.github.rejatkrishnan.lodestar.plan;

/** A ball on the floor in one picture, as this robot sees it. */
public final class BallSighting {
    /** Which kind of ball it is. */
    public final BallKind kind;

    /** Where its middle is, in inches from this robot's center. */
    public final double ahead, left;

    /** Inches along the floor from the lens. */
    public final double away;

    public BallSighting(BallKind kind, double ahead, double left, double away) {
        this.kind = kind;
        this.ahead = ahead;
        this.left = left;
        this.away = away;
    }

    @Override
    public String toString() {
        return String.format(java.util.Locale.US, "%s %.1f ahead, %.1f left", kind, ahead, left);
    }
}
