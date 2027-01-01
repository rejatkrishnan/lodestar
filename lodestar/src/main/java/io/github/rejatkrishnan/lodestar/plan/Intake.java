package io.github.rejatkrishnan.lodestar.plan;

/** Where balls get into a robot. */
public final class Intake {
    /** It ends so many inches before both sides of the robot, if nobody has said how wide it is. */
    private static final double ENDS = 2;

    /** Half its width in inches. */
    public final double half;

    /** Where it looks, in radians to the left of the robot's front. */
    public final double faces;

    /** It gets hold of a ball once the middle of that is so many inches in front of the robot. Below 0, that is behind the robot's front edge. */
    public final double reaches;

    /** How many inches the robot reaches from its middle to the intake, and to both sides of that. */
    final double reach, side;

    /**
     * So many inches from the middle of the robot, a ball counts as in: at the robot's front edge, or behind that if the intake doesn't get hold of
     * it any sooner. Nobody knows exactly where a ball lies, so nothing counts on an intake that reaches further than the robot.
     */
    final double line;

    /** But it may get hold of a ball so many inches before that. */
    final double early;

    /** One that gets hold of a ball right below the front edge of the robot. */
    public Intake(double length, double width, double itsWidth, double degrees) {
        this(length, width, itsWidth, degrees, 0);
    }

    /**
     * @param length how long the robot is, in inches, and {@code width} how wide
     * @param itsWidth how wide the intake is, or 0 if nobody knows
     * @param degrees where it is: 0 in front, 90 on the left side, 180 behind
     * @param reaches how many inches the middle of a ball is in front of the robot when the intake gets hold of that
     */
    public Intake(double length, double width, double itsWidth, double degrees, double reaches) {
        this.reaches = reaches;
        faces = Math.toRadians(90 * Math.round(degrees / 90));
        boolean aside = Math.abs(Math.sin(faces)) > 0.5;
        reach = (aside ? width : length) / 2;
        line = reach + Math.min(0, reaches);
        early = Math.max(0, reaches);
        side = (aside ? length : width) / 2;
        half = itsWidth > 0 ? Math.min(side, itsWidth / 2) : side - ENDS;
    }

    /** Once the middle of a ball with this radius is no more than so many inches in front of the robot, the intake touches it. */
    double touches(double radius) {
        return Math.max(radius, early);
    }
}
