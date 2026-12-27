package io.github.rejatkrishnan.lodestar.ftc;

import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import java.util.function.Supplier;

/**
 * After STOP a robot rolls on for up to half a second, and somebody may press INIT before that. Its sensors begin anew then, so whatever the
 * robot does meanwhile would be lost. A gyro even has to stand still while it begins.
 */
final class RollsOut {
    /** No robot rolls for longer than so many seconds. If it still moves then, somebody carries it. */
    private static final double LONGEST = 1;

    /** The robot stands when it moves less than this in {@code WAITS} milliseconds, in inches and in radians. */
    private static final double INCHES = 0.02, RADIANS = 0.003;
    private static final long WAITS = 25;

    private RollsOut() {}

    /**
     * Waits until the robot stands still.
     *
     * @param place where a sensor says that the robot is, or null when it does not answer. This does not wait for a sensor like that
     * @return what the sensor has said last
     */
    static Pose until(Supplier<Pose> place) {
        Pose before = place.get();
        try {
            for (double end = Clock.SYSTEM.seconds() + LONGEST; before != null && Clock.SYSTEM.seconds() < end; ) {
                Thread.sleep(WAITS);
                Pose now = place.get();
                if (now == null || now.distanceTo(before) < INCHES && Math.abs(now.heading - before.heading) < RADIANS) break;
                before = now;
            }
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt(); // somebody has pressed STOP
        }
        return before;
    }
}
