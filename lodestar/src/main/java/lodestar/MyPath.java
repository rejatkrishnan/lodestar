package lodestar;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import io.github.rejatkrishnan.lodestar.ftc.BlocksProgram;
import org.firstinspires.ftc.robotcore.external.ExportClassToBlocks;
import org.firstinspires.ftc.robotcore.external.ExportToBlocks;

/**
 * Blocks that drive along a path, for teams that program with FTC Blocks. A path has lines and curves, and the robot doesn't stop between them.
 * It is drawn in the path maker, or put together from blocks. Then it begins where the robot is. In Java, write {@code Path.from(...)} instead.
 */
@ExportClassToBlocks
public final class MyPath {
    private static final int HUE = 35;

    private MyPath() {}

    // Whoever changes this file: programs that teams have saved find a block by the name of its method and by the types of its parameters.
    // So neither may ever change. New blocks are welcome.

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "The path goes on in a straight line to this place. The robot turns to the heading on the way.",
            parameterLabels = {"", "x", "y", "heading"}, parameterDefaultValues = {"", "0", "0", "0"})
    public static void lineTo(LinearOpMode opMode, double x, double y, double heading) {
        BlocksProgram.of(opMode).lineTo(x, y, heading);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "The path goes on in a curve to this place. The curve bends toward another one, without touching it.",
            parameterLabels = {"", "bends toward x", "bends toward y", "x", "y", "heading"},
            parameterDefaultValues = {"", "0", "0", "0", "0", "0"})
    public static void curveTo(LinearOpMode opMode, double bendX, double bendY, double x, double y, double heading) {
        BlocksProgram.of(opMode).curveTo(bendX, bendY, x, y, heading);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "On the line or curve before this block, the front of the robot looks where it drives, as with a car. The heading there"
                    + " does not count then.",
            parameterLabels = {""}, parameterDefaultValues = {""})
    public static void faceForward(LinearOpMode opMode) {
        BlocksProgram.of(opMode).face(1);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "On the line or curve before this block, the back of the robot looks where it drives. The heading there does not count then.",
            parameterLabels = {""}, parameterDefaultValues = {""})
    public static void faceBackward(LinearOpMode opMode) {
        BlocksProgram.of(opMode).face(-1);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "The robot drives no faster than this on the line or curve before this block, and on everything behind it.",
            parameterLabels = {"", "inches per second"}, parameterDefaultValues = {"", "20"})
    public static void maxSpeed(LinearOpMode opMode, double inchesPerSecond) {
        BlocksProgram.of(opMode).maxSpeed(inchesPerSecond);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Drives a path that you have drawn in the path maker of Lodestar. Open http://192.168.43.1:8888/paths on a laptop for that.",
            parameterLabels = {"", "name of the path", "wait until it is there"}, parameterDefaultValues = {"", "toLaunch", "true"})
    public static void driveDrawn(LinearOpMode opMode, String name, boolean wait) {
        BlocksProgram.of(opMode).driveDrawn(name, wait);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Drives all lines and curves since the last path, without a stop.",
            parameterLabels = {"", "wait until it is there"}, parameterDefaultValues = {"", "true"})
    public static void drive(LinearOpMode opMode, boolean wait) {
        BlocksProgram.of(opMode).drivePath(wait);
    }
}
