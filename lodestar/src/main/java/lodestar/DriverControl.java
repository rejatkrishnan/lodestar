package lodestar;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import io.github.rejatkrishnan.lodestar.ftc.BlocksProgram;
import org.firstinspires.ftc.robotcore.external.ExportClassToBlocks;
import org.firstinspires.ftc.robotcore.external.ExportToBlocks;

/** Blocks for driving with a gamepad, for teams that program with FTC Blocks. In Java, write a class that extends {@code LodestarTeleOp} instead. */
@ExportClassToBlocks
public final class DriverControl {
    private static final int HUE = 290;

    private DriverControl() {}

    // Whoever changes this file: programs that teams have saved find a block by the name of its method and by the types of its parameters.
    // So neither may ever change. New blocks are welcome.

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Put this first. The robot goes on from where the autonomous has left it.",
            parameterLabels = {"", "blue alliance"}, parameterDefaultValues = {"", "false"})
    public static void getReady(LinearOpMode opMode, boolean blue) {
        BlocksProgram.of(opMode).getReady(blue);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Drives with gamepad1: the left stick moves the robot, the right stick turns it. Up on the stick is away from the driver, or"
                    + " with plain wheels where the front points. Put this into the loop, so that it runs over and over.",
            parameterLabels = {"", "speed from 0 to 1"}, parameterDefaultValues = {"", "1"})
    public static void driveWithSticks(LinearOpMode opMode, double speed) {
        BlocksProgram.of(opMode).driveWithSticks(speed);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "The front of the robot points at a place on the field while the driver moves around. Put this into the loop, for example"
                    + " for as long as a button is pressed.",
            parameterLabels = {"", "x", "y"}, parameterDefaultValues = {"", "0", "0"})
    public static void aimAt(LinearOpMode opMode, double x, double y) {
        BlocksProgram.of(opMode).aimAt(x, y);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Up on the stick is from now on where the front of the robot points, wherever the driver stands.",
            parameterLabels = {""}, parameterDefaultValues = {""})
    public static void robotCentric(LinearOpMode opMode) {
        BlocksProgram.of(opMode).robotCentric();
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Tells the robot that its front points straight away from the driver right now. For a button, in case up on the stick is not"
                    + " up any more.",
            parameterLabels = {""}, parameterDefaultValues = {""})
    public static void resetForward(LinearOpMode opMode) {
        BlocksProgram.of(opMode).resetForward();
    }
}
