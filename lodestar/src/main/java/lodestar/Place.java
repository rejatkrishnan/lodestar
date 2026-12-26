package lodestar;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import io.github.rejatkrishnan.lodestar.ftc.BlocksProgram;
import org.firstinspires.ftc.robotcore.external.ExportClassToBlocks;
import org.firstinspires.ftc.robotcore.external.ExportToBlocks;

/**
 * Blocks that tell where the robot is, for teams that program with FTC Blocks. For the blue alliance, too, the numbers are as red sees the field.
 * In Java, use {@code robot.pose()} instead.
 */
@ExportClassToBlocks
public final class Place {
    private static final int HUE = 180;

    private Place() {}

    // Whoever changes this file: programs that teams have saved find a block by the name of its method and by the types of its parameters.
    // So neither may ever change. New blocks are welcome.

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Where the middle of the robot is, in inches. The middle of the field is 0, and the audience side is 70.",
            parameterLabels = {""}, parameterDefaultValues = {""})
    public static double x(LinearOpMode opMode) {
        return BlocksProgram.of(opMode).x();
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Where the middle of the robot is, in inches. The middle of the field is 0, and the red wall is -70.",
            parameterLabels = {""}, parameterDefaultValues = {""})
    public static double y(LinearOpMode opMode) {
        return BlocksProgram.of(opMode).y();
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Which way the robot faces, in degrees. 0 looks toward the audience, 90 away from the red wall.",
            parameterLabels = {""}, parameterDefaultValues = {""})
    public static double heading(LinearOpMode opMode) {
        return BlocksProgram.of(opMode).heading();
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Inches from the middle of the robot to a place on the field.",
            parameterLabels = {"", "x", "y"}, parameterDefaultValues = {"", "0", "0"})
    public static double distanceTo(LinearOpMode opMode, double x, double y) {
        return BlocksProgram.of(opMode).distanceTo(x, y);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "False as long as nobody has said where the robot is, and no camera has found out.",
            parameterLabels = {""}, parameterDefaultValues = {""})
    public static boolean isKnown(LinearOpMode opMode) {
        return BlocksProgram.of(opMode).isPlaceKnown();
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Tells the robot where it is right now.",
            parameterLabels = {"", "x", "y", "heading"}, parameterDefaultValues = {"", "0", "0", "0"})
    public static void set(LinearOpMode opMode, double x, double y, double heading) {
        BlocksProgram.of(opMode).setPlace(x, y, heading);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "One line for the Driver Station: whether the robot is ready, and after START where it is.",
            parameterLabels = {""}, parameterDefaultValues = {""})
    public static String status(LinearOpMode opMode) {
        return BlocksProgram.of(opMode).status();
    }
}
