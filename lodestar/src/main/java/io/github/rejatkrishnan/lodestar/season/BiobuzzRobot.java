package io.github.rejatkrishnan.lodestar.season;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Commands;
import java.util.function.DoubleSupplier;

/**
 * What a robot does with the balls of BIOBUZZ. {@link BiobuzzAuto} and {@link Teleport} ask for it.
 *
 * <p>Most robots don't need this. A robot with one {@code Flywheel} and one or two {@code Roller}s in Robot.java is understood without it: the
 * roller with "intake" in its name takes balls in, or else the first one. If there is one more, that one pushes them into the flywheel, or
 * else the intake does. It launches from the nearest {@code .shot(inches, rpm)}.
 *
 * <p>If yours works in another way, say how in Robot.java:
 *
 * <pre>{@code
 * public class Robot extends LodestarRobot implements BiobuzzRobot {
 *     // ... your mechanisms, as always
 *
 *     public Command collect() {
 *         return intake.in();
 *     }
 *
 *     public Command getReady(DoubleSupplier inchesToHive) {
 *         return launcher.trackDistance(inchesToHive);
 *     }
 *
 *     public Command launch(int balls) {
 *         return Commands.sequence(Commands.waitUntil(launcher::ready).timeout(1), feeder.in().timeout(0.35 * balls));
 *     }
 * }
 * }</pre>
 */
public interface BiobuzzRobot {
    /**
     * Takes balls in until it is stopped. It starts just before the robot gets to them.
     *
     * <p>If {@link #launch} needs nothing else than this and a {@code Flywheel}, the same roller does both. Then the robot first stops the flywheel,
     * because otherwise it would launch each ball as soon as that comes in.
     */
    Command collect();

    /** Launches so many balls and then finishes. The robot is standing still and aimed. */
    Command launch(int balls);

    /**
     * Gets the launcher ready while the robot drives, until it is stopped. It goes on while the robot launches, unless {@link #launch} uses the
     * same mechanism.
     */
    default Command getReady(DoubleSupplier inchesToHive) {
        return Commands.nothing();
    }

    /**
     * Balls in the robot, if your own code can tell. Otherwise -1. You don't need this for a {@code Sensor} in Robot.java that says
     * {@code countsBalls()} or {@code atBall(...)}, because the robot counts with that by itself.
     */
    default int held() {
        return -1;
    }

    /** Whether the robot can also pick up NECTAR, the larger balls. It never takes those of the other alliance (rule G408). */
    default boolean takesNectar() {
        return false;
    }

    /** Inches from the middle of the HIVE's opening to the middle of the robot when it launches. */
    default double launchFrom() {
        return LaunchPlaces.USUAL;
    }
}
