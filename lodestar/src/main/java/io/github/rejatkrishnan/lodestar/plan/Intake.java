package io.github.rejatkrishnan.lodestar.plan;

/** Where balls get into a robot. */
public final class Intake {
    /** It ends so many inches before both sides of the robot, if nobody has said how wide it is. */
    private static final double ENDS = 2;

    /** Half its width in inches. */
    public final double half;

    /** Where it looks, in radians to the left of the robot's front. */
    public final double faces;

    /** How many inches the robot reaches from its middle to the intake, and to both sides of that. */
    final double reach, side;

    /**
     * @param length how long the robot is, in inches, and {@code width} how wide
     * @param itsWidth how wide the intake is, or 0 if nobody knows
     * @param degrees where it is: 0 in front, 90 on the left side, 180 behind
     */
    public Intake(double length, double width, double itsWidth, double degrees) {
        faces = Math.toRadians(90 * Math.round(degrees / 90));
        boolean aside = Math.abs(Math.sin(faces)) > 0.5;
        reach = (aside ? width : length) / 2;
        side = (aside ? length : width) / 2;
        half = itsWidth > 0 ? Math.min(side, itsWidth / 2) : side - ENDS;
    }
}
