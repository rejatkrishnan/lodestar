package io.github.rejatkrishnan.lodestar.plan;

/** Something that stands on the floor and is too tall to be a ball, seen from this robot. */
public final class RobotSighting {
    /** When the picture was taken, on the robot's clock, in seconds. */
    public final double time;

    /** Inches in front of this robot's center, and to the left of it, to the middle of the near side. */
    public final double ahead, left;

    /** Inches across, as far as it can be seen. */
    public final double width;

    public RobotSighting(double time, double ahead, double left, double width) {
        this.time = time;
        this.ahead = ahead;
        this.left = left;
        this.width = width;
    }
}
