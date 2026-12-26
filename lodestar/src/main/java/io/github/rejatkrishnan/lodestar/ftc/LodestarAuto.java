package io.github.rejatkrishnan.lodestar.ftc;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Commands;
import io.github.rejatkrishnan.lodestar.geometry.Pose;

/**
 * An autonomous. Say where the robot starts and what it should do.
 *
 * <pre>{@code
 * @Autonomous(name = "Simple auto")
 * public class SimpleAuto extends LodestarAuto {
 *     private final Robot robot = use(new Robot());
 *     private final Pose start = Pose.of(60, -12, 180);
 *
 *     @Override
 *     protected Pose startPose() {
 *         return start;
 *     }
 *
 *     @Override
 *     protected Command plan() {
 *         Path toHive = Path.from(start).lineTo(40, -12).build();
 *         return sequence(
 *                 robot.drive.follow(toHive),
 *                 robot.claw.to("open"));
 *     }
 * }
 * }</pre>
 *
 * <p>{@link #plan} runs once during INIT, so paths are worked out before the match begins.
 */
public abstract class LodestarAuto extends LodestarOpMode {
    /** Inches a camera may move the robot at once. Hits that the odometry misses are hardly ever worse. */
    static final double FARTHEST_MOVE = 12;

    private Command plan;

    /**
     * Where the center of the robot is, and where it faces, when the match starts. Until then you may move the robot. Once
     * nobody touches it any more, it takes this as its position.
     */
    protected abstract Pose startPose();

    /** Everything the robot does, as one command. */
    protected abstract Command plan();

    @Override
    public final void prepare() {
        Pose start = startPose();
        if (start == null || !start.isFinite()) {
            throw new IllegalStateException("startPose() returned " + start + ". It has to return a place, such as Pose.of(60, -12, 180).");
        }
        robot().drive.setPose(start);
        robot().drive.localization().farthestMove(FARTHEST_MOVE);
        robot().scheduler().holdBack(robot().drive);
        Command all = plan();
        if (all == null) throw new IllegalStateException("plan() returned null. It has to return a command, such as sequence(...).");
        plan = Commands.sequence(all).named("plan"); // so the log says when it is done
    }

    @Override
    final boolean startsInAKnownPlace() {
        return true;
    }

    @Override
    final void isInPlace() {
        robot().drive.setPose(startPose());
    }

    @Override
    public final void begin() {
        robot().scheduler().holdBack(null);
        // Without the right numbers the robot could drive anywhere. The screen says what to do.
        if (robot().notReady() == null) robot().run(plan);
    }

    /** True once the whole plan has finished. */
    public final boolean isFinished() {
        return begun && !robot().scheduler().isRunning(plan);
    }
}
