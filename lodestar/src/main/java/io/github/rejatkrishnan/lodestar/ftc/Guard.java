package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.RobotLog;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import java.lang.reflect.Field;

/**
 * Looks after a robot while the team's code is busy with something else, for example because it sleeps. A motor goes on with what it was told
 * last, so without anybody to run its loops, the robot would drive into the wall.
 */
final class Guard implements Runnable {
    /** Milliseconds from one look to the next, and between two loops that it runs itself, so that others get a turn, too. */
    private static final int EVERY = 5, BREAK = 1;

    /** What says that an OpMode has to stop, and what error has ended it. FIRST's app keeps that to itself. */
    private static final Field STOP = inside("stopRequested", boolean.class), ERROR = inside("exception", RuntimeException.class),
            NO_CLASS = inside("noClassDefFoundError", NoClassDefFoundError.class);

    /** If nobody can tell whether STOP has been pressed, the robot goes on by itself only for so many seconds. */
    private static final double BLINDLY = 1;

    private final LodestarRobot robot;
    private final OpMode opMode;

    private Guard(LodestarRobot robot, OpMode opMode) {
        this.robot = robot;
        this.opMode = opMode;
    }

    /** Looks after a robot until it is closed, or somebody presses STOP. */
    static void watch(LodestarRobot robot, OpMode opMode) {
        Thread thread = new Thread(new Guard(robot, opMode), "Lodestar guard");
        thread.setDaemon(true);
        thread.start();
    }

    private static Field inside(String name, Class<?> type) {
        try {
            Field f = OpMode.class.getSuperclass().getDeclaredField(name);
            f.setAccessible(true);
            return f.getType() == type ? f : null;
        } catch (NoSuchFieldException | RuntimeException e) {
            return null; // another version of FIRST's app
        }
    }

    /** True once somebody has pressed STOP, as far as anybody can tell. */
    static boolean hasToStop(OpMode opMode) {
        if (opMode instanceof LinearOpMode) return ((LinearOpMode) opMode).isStopRequested();
        try {
            return STOP != null && STOP.getBoolean(opMode);
        } catch (IllegalAccessException e) {
            return false;
        }
    }

    /** The error in the team's code that has ended an OpMode, or null if there was none, or if nobody can tell. */
    static Throwable errorOf(OpMode opMode) {
        try {
            Object error = ERROR == null ? null : ERROR.get(opMode);
            return (Throwable) (error == null && NO_CLASS != null ? NO_CLASS.get(opMode) : error);
        } catch (IllegalAccessException e) {
            return null;
        }
    }

    @Override
    public void run() {
        try {
            boolean canTell = STOP != null || opMode instanceof LinearOpMode;
            while (robot.goOnAlone(!hasToStop(opMode) && (canTell || robot.isAloneFor() < BLINDLY))) {
                Thread.sleep(robot.isAloneFor() > 0 ? BREAK : EVERY);
            }
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        } catch (RuntimeException | Error e) { // one that nobody catches would end the whole app
            RobotLog.ee("Lodestar", e, "Nobody looks after the robot any more");
        }
    }
}
