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

    /**
     * True if it goes on to the left, or to the right, but outside of the picture or behind something that is nearer. So its middle is further
     * that way.
     */
    public final boolean onLeft, onRight;

    /** Its near side, and where its middle is if it is a robot. */
    final NearSide side;

    /** How many inches ahead and left of this robot's center the camera is. */
    final double lensAhead, lensLeft;

    public RobotSighting(double time, double ahead, double left, double width) {
        this(time, ahead, left, width, false, false, false);
    }

    public RobotSighting(double time, double ahead, double left, double width, boolean orNearer, boolean onLeft, boolean onRight) {
        this(time, ahead, left, width, orNearer, onLeft, onRight, side(ahead, left, width, orNearer), 0, 0);
    }

    RobotSighting(
            double time, double ahead, double left, double width, boolean orNearer, boolean onLeft, boolean onRight, NearSide side, double lensAhead,
            double lensLeft) {
        this.time = time;
        this.ahead = ahead;
        this.left = left;
        this.width = width;
        this.orNearer = orNearer;
        this.onLeft = onLeft;
        this.onRight = onRight;
        this.side = side;
        this.lensAhead = lensAhead;
        this.lensLeft = lensLeft;
        side.fit(onLeft, onRight);
    }

    /** Whether this is wider than one robot. */
    boolean isWide() {
        return width > EdgeGroups.TWO;
    }

    /** A side that is flat. */
    private static NearSide side(double ahead, double left, double width, boolean orNearer) {
        double range = Math.max(1, Math.hypot(ahead, left)), a = -left / range * width / 2, l = ahead / range * width / 2;
        NearSide side = new NearSide(3, 0, 0);
        for (int i = -1; i <= 1; i++) side.add(ahead + i * a, left + i * l, orNearer);
        return side;
    }
}
