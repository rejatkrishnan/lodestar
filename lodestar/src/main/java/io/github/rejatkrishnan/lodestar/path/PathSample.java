package io.github.rejatkrishnan.lodestar.path;

/** Everything about one point on a path. Reused between loops so that following creates no garbage. */
public final class PathSample {
    /** Inches from the start. */
    public double s;

    public double x, y;

    /** Unit vector along the path. */
    public double tx, ty;

    /** Signed curvature, 1/inches. Positive curves left. */
    public double curvature;

    /** Heading the robot should have, radians, and its first two derivatives per inch. */
    public double heading, headingRate, headingAccel;
}
