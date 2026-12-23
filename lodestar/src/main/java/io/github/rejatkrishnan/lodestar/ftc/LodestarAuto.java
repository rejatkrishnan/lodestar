package io.github.rejatkrishnan.lodestar.ftc;

import io.github.rejatkrishnan.lodestar.command.Command;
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
        robot().drive.setPose(startPose());
        plan = plan();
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
        // Without the right numbers the robot could drive anywhere. The screen says what to do.
        if (robot().notReady() == null) robot().run(plan);
    }

    /** True once the whole plan has finished. */
    public final boolean isFinished() {
        return plan != null && !robot().scheduler().isRunning(plan);
    }
}
