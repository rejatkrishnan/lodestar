package org.firstinspires.ftc.teamcode.race;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.path.PathSample;
import java.util.ArrayDeque;
import java.util.Deque;

/** Measures one drive, in the same way for whoever drives. It goes by the robot's odometry wheels. */
public final class Referee extends Command {
    /** The robot has arrived when it is this close to the end and this slow, and stays so for a quarter of a second. */
    static final double INCHES = 1, DEGREES = 2, INCHES_PER_SECOND = 2, STAYS = 0.25;

    /** The drive goes on for so many seconds after that, to see where the robot comes to rest. */
    private static final double AFTERWARD = 0.5;

    /** After so many seconds, or so many inches away from the path, a drive has failed. */
    static final double LONGEST = 8, FARTHEST = 18;

    /** The speed is how far the robot has come in this many seconds. */
    private static final double SPEED_OVER = 0.1;

    private final LodestarRobot robot;
    private final Path path;
    private final PathSample nearest = new PathSample();
    private final Deque<double[]> lately = new ArrayDeque<>(); // seconds, x, y
    private double along, closeSince, squares;
    private int looks;

    /** Whether the robot has arrived, and after how many seconds. */
    boolean arrived;
    double seconds;

    /** Inches from the path: the most, and the root of the mean square. */
    double furthest, typical;

    /** Inches past the end, and where the robot stood when the drive was over. */
    double pastTheEnd, endInches, endDegrees;

    public Referee(LodestarRobot robot, Path path) {
        this.robot = robot;
        this.path = path;
        named("referee");
    }

    @Override
    protected void start() {
        lately.clear();
        along = squares = furthest = typical = pastTheEnd = 0;
        looks = 0;
        closeSince = Double.NaN;
        arrived = false;
        seconds = LONGEST;
    }

    @Override
    protected void run() {
        double now = elapsed();
        Pose p = robot.pose(), end = path.end();
        along = path.closest(p.x, p.y, along, nearest);
        double off = (p.y - nearest.y) * nearest.tx - (p.x - nearest.x) * nearest.ty;
        if (along < path.length() - 0.5) {
            furthest = Math.max(furthest, Math.abs(off));
            squares += off * off;
            typical = Math.sqrt(squares / ++looks);
        } else {
            pastTheEnd = Math.max(pastTheEnd, (p.x - end.x) * nearest.tx + (p.y - end.y) * nearest.ty);
        }
        endInches = p.distanceTo(end);
        endDegrees = Math.abs(p.headingErrorDegrees(end));
        if (endInches > INCHES || endDegrees > DEGREES || speed(now, p) > INCHES_PER_SECOND) closeSince = Double.NaN;
        else if (Double.isNaN(closeSince)) closeSince = now;
        if (!arrived && now - closeSince >= STAYS) {
            arrived = true;
            seconds = closeSince;
        }
    }

    private double speed(double now, Pose p) {
        lately.add(new double[] {now, p.x, p.y});
        while (lately.size() > 2 && now - lately.peek()[0] > SPEED_OVER) lately.remove();
        double[] before = lately.peek();
        return Math.hypot(p.x - before[1], p.y - before[2]) / Math.max(0.001, now - before[0]);
    }

    @Override
    protected boolean isDone() {
        return elapsed() > (arrived ? seconds + AFTERWARD : LONGEST) || furthest > FARTHEST;
    }
}
