package lodestar;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import io.github.rejatkrishnan.lodestar.ftc.BlocksProgram;
import org.firstinspires.ftc.robotcore.external.ExportClassToBlocks;
import org.firstinspires.ftc.robotcore.external.ExportToBlocks;

/**
 * Blocks that drive a robot to places on the field, for teams that program with FTC Blocks. All places are in inches and degrees, as the red
 * alliance sees the field. In Java, write a class that extends {@code LodestarAuto} instead.
 */
@ExportClassToBlocks
public final class Auto {
    private static final int HUE = 145;
    private static final String WAIT = "wait until it is there";

    private Auto() {}

    // Whoever changes this file: programs that teams have saved find a block by the name of its method and by the types of its parameters.
    // So neither may ever change. New blocks are welcome.

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Put this first. It says where the middle of the robot is when the match starts, and which way it faces. For blue, write the"
                    + " numbers for red. They are turned around for you.",
            parameterLabels = {"", "x", "y", "heading", "blue alliance"},
            parameterDefaultValues = {"", "0", "0", "0", "false"})
    public static void startAt(LinearOpMode opMode, double x, double y, double heading, boolean blue) {
        BlocksProgram.of(opMode).startAt(x, y, heading, blue);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Put this first, instead of startAt. The robot starts where a path begins that you have drawn in the path maker of Lodestar.",
            parameterLabels = {"", "name of the path", "blue alliance"}, parameterDefaultValues = {"", "toLaunch", "false"})
    public static void startAtPath(LinearOpMode opMode, String name, boolean blue) {
        BlocksProgram.of(opMode).startAtPath(name, blue);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Waits until START is pressed. Meanwhile the Driver Station says whether the robot is ready.",
            parameterLabels = {""}, parameterDefaultValues = {""})
    public static void waitForStart(LinearOpMode opMode) {
        BlocksProgram.of(opMode).waitForStart();
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Drives straight to a place, turns to the heading on the way, and holds the robot there.",
            parameterLabels = {"", "x", "y", "heading", WAIT},
            parameterDefaultValues = {"", "0", "0", "0", "true"})
    public static void driveTo(LinearOpMode opMode, double x, double y, double heading, boolean wait) {
        BlocksProgram.of(opMode).driveTo(x, y, heading, wait);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Drives to a place around everything that stands on the field, such as the HIVE. The robot finds a quick way there by itself."
                    + " Say how large it is with the block MyRobot.size in Robot Setup.",
            parameterLabels = {"", "x", "y", "heading", WAIT},
            parameterDefaultValues = {"", "0", "0", "0", "true"})
    public static void findWayTo(LinearOpMode opMode, double x, double y, double heading, boolean wait) {
        BlocksProgram.of(opMode).findWayTo(x, y, heading, wait);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Turns on the spot. 0 looks toward the audience, 90 away from the red wall.",
            parameterLabels = {"", "heading", WAIT}, parameterDefaultValues = {"", "90", "true"})
    public static void turnTo(LinearOpMode opMode, double heading, boolean wait) {
        BlocksProgram.of(opMode).turnTo(heading, wait);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Turns on the spot until the front of the robot points at a place.",
            parameterLabels = {"", "x", "y", WAIT}, parameterDefaultValues = {"", "0", "0", "true"})
    public static void face(LinearOpMode opMode, double x, double y, boolean wait) {
        BlocksProgram.of(opMode).face(x, y, wait);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Lays one side of the robot flat against the nearest wall, so that it knows its exact place again. The robot has to be within 2"
                    + " feet of the wall. Leave out the sides that are not flat.",
            parameterLabels = {"", "flat sides", WAIT},
            parameterDefaultValues = {"", "front, back, left, right", "true"})
    public static void squareUp(LinearOpMode opMode, String flatSides, boolean wait) {
        BlocksProgram.of(opMode).squareUp(flatSides, false, wait);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "The same with both walls of the nearest corner, one after the other.",
            parameterLabels = {"", "flat sides", WAIT},
            parameterDefaultValues = {"", "front, back, left, right", "true"})
    public static void squareUpInCorner(LinearOpMode opMode, String flatSides, boolean wait) {
        BlocksProgram.of(opMode).squareUp(flatSides, true, wait);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Lets go of the wheels.", parameterLabels = {""}, parameterDefaultValues = {""})
    public static void stop(LinearOpMode opMode) {
        BlocksProgram.of(opMode).stop();
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "The robot drives no faster than this from now on. 0 takes the limit away.",
            parameterLabels = {"", "inches per second"}, parameterDefaultValues = {"", "30"})
    public static void limitSpeed(LinearOpMode opMode, double inchesPerSecond) {
        BlocksProgram.of(opMode).limitSpeed(inchesPerSecond);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Waits, while the robot holds its place and its launcher and its lift go on.",
            parameterLabels = {"", "seconds"}, parameterDefaultValues = {"", "1"})
    public static void waitSeconds(LinearOpMode opMode, double seconds) {
        BlocksProgram.of(opMode).waitSeconds(seconds);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Waits until the robot is where the last block has sent it.", parameterLabels = {""}, parameterDefaultValues = {""})
    public static void waitUntilThere(LinearOpMode opMode) {
        BlocksProgram.of(opMode).waitUntilThere();
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Waits until the robot has only so many inches left to drive. So the next blocks can do something while it still drives.",
            parameterLabels = {"", "inches"}, parameterDefaultValues = {"", "10"})
    public static void waitUntilInchesLeft(LinearOpMode opMode, double inches) {
        BlocksProgram.of(opMode).waitUntilInchesLeft(inches);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "True while the robot is on its way to where the last block has sent it.",
            parameterLabels = {""}, parameterDefaultValues = {""})
    public static boolean isDriving(LinearOpMode opMode) {
        return BlocksProgram.of(opMode).isDriving();
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "How many inches the robot has left to drive.", parameterLabels = {""}, parameterDefaultValues = {""})
    public static double inchesLeft(LinearOpMode opMode) {
        return BlocksProgram.of(opMode).inchesLeft();
    }
}
