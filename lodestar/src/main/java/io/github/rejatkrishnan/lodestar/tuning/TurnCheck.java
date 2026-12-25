package io.github.rejatkrishnan.lodestar.tuning;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import java.util.Locale;

/**
 * Finds how much the heading counts too much or too little. Turn the robot ten times, line it up exactly as it
 * was, and what the heading is off by is the error of ten turns.
 */
public final class TurnCheck {
    private final LodestarRobot robot;
    private double start, startHeading;
    private int gaps;

    public TurnCheck(LodestarRobot robot) {
        this.robot = robot;
        begin();
    }

    /** Counts from the way the robot faces now. */
    public void begin() {
        start = robot.drive.odometry().pose().heading;
        startHeading = robot.pose().heading;
        gaps = robot.drive.odometry().gaps();
    }

    /** Turns since then. Turning right counts down. */
    public double turns() {
        return (robot.drive.odometry().pose().heading - start) / (2 * Math.PI);
    }

    /**
     * The robot faces exactly the way it did at the start. Corrects the heading and saves that on the robot.
     *
     * @return what happened, for the Driver Station
     */
    public String linedUp() {
        double turns = turns();
        double real = Math.rint(turns);
        if (Math.abs(real) < 5) {
            return "Turn it ten times in one direction first, and line it up exactly as it was at the start.";
        }
        if (robot.odometryProblem() != null || robot.drive.odometry().gaps() > gaps) {
            return "The odometry did not work all the time, so this does not count. Check its cables, press B, and turn it ten times again.";
        }
        double factor = real / turns;
        if (Math.abs(factor - 1) > 0.02) {
            return String.format(Locale.US, "It counted %.2f turns, too far from a whole number. Nothing was changed.",
                    Math.abs(turns));
        }
        robot.correctHeading(factor);
        Pose p = robot.pose();
        robot.drive.setPose(new Pose(p.x, p.y, startHeading));
        begin();
        return String.format(Locale.US, "Saved. The heading was %.1f degrees off after %.0f turns, and is corrected now.",
                Math.abs(turns - real) * 360, Math.abs(real));
    }
}
