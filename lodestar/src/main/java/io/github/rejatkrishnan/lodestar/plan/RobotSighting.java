package io.github.rejatkrishnan.lodestar.plan;

/** Something that stands on the floor and is too tall to be a ball, seen from this robot. */
public final class RobotSighting {
    /** When the picture was taken, on the robot's clock, in seconds. */
    public final double time;

    /** Inches in front of this robot's center, and to the left of it, to the middle of the near side. */
    public final double ahead, left;

    /** Inches across, as far as it can be seen. */
    public final double width;

    /** True if it may also be nearer, in the same direction, because the camera can't see its lower end any more. */
    public final boolean orNearer;

    /** True if it goes on beyond the left edge of the picture, or beyond the right one, so that its middle is further that way. */
    public final boolean onLeft, onRight;

    public RobotSighting(double time, double ahead, double left, double width) {
        this(time, ahead, left, width, false, false, false);
    }

    public RobotSighting(double time, double ahead, double left, double width, boolean orNearer, boolean onLeft, boolean onRight) {
        this.time = time;
        this.ahead = ahead;
        this.left = left;
        this.width = width;
        this.orNearer = orNearer;
        this.onLeft = onLeft;
        this.onRight = onRight;
    }
}
