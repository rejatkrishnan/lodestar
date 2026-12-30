package io.github.rejatkrishnan.lodestar.plan;

/** A kind of ball that lies on the floor in a game, for a camera that looks for them. */
public final class BallKind {
    /** What the game calls it, such as "POLLEN". */
    public final String name;

    /** Inches from one side to the other. */
    public final double thick;

    /** Red, green and blue in white light, as in 0xffd030. */
    public final int color;

    public BallKind(String name, double thick, int color) {
        this.name = name;
        this.thick = thick;
        this.color = color;
    }

    @Override
    public String toString() {
        return name;
    }
}
