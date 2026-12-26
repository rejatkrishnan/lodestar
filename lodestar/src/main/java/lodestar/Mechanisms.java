package lodestar;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import io.github.rejatkrishnan.lodestar.ftc.BlocksProgram;
import org.firstinspires.ftc.robotcore.external.ExportClassToBlocks;
import org.firstinspires.ftc.robotcore.external.ExportToBlocks;

/**
 * Blocks for launchers, lifts, arms and turrets, for teams that program with FTC Blocks. A mechanism is called like its motor. If the robot has
 * only one lift, then "lift" is always right, too. The same goes for an arm, a turret and a launcher.
 *
 * <p>In Java, use {@code Flywheel} and {@code PositionMotor} instead.
 */
@ExportClassToBlocks
public final class Mechanisms {
    private static final int HUE = 0;

    private Mechanisms() {}

    // Whoever changes this file: programs that teams have saved find a block by the name of its method and by the types of its parameters.
    // So neither may ever change. New blocks are welcome.

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Spins a launcher and holds its speed, whatever the battery does.",
            parameterLabels = {"", "name", "turns per minute", "wait until it is that fast"},
            parameterDefaultValues = {"", "launcher", "2600", "true"})
    public static void spin(LinearOpMode opMode, String name, double rpm, boolean wait) {
        BlocksProgram.of(opMode).spin(name, rpm, wait);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Moves a lift to a height in inches, or an arm or a turret to an angle in degrees, and holds it there.",
            parameterLabels = {"", "name", "position", "wait until it is there"},
            parameterDefaultValues = {"", "lift", "0", "true"})
    public static void moveTo(LinearOpMode opMode, String name, double position, boolean wait) {
        BlocksProgram.of(opMode).moveTo(name, position, wait);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Moves a lift, an arm or a turret by hand, for example with a stick. It holds where you let go. Put this into the loop, so"
                    + " that it runs over and over.",
            parameterLabels = {"", "name", "power from -1 to 1"}, parameterDefaultValues = {"", "lift", "0"})
    public static void byHand(LinearOpMode opMode, String name, double power) {
        BlocksProgram.of(opMode).byHand(name, power);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Switches a launcher off.", parameterLabels = {"", "name"}, parameterDefaultValues = {"", "launcher"})
    public static void off(LinearOpMode opMode, String name) {
        BlocksProgram.of(opMode).off(name);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "True when a launcher is at its speed, or when a lift, an arm or a turret is where it should be.",
            parameterLabels = {"", "name"}, parameterDefaultValues = {"", "launcher"})
    public static boolean isReady(LinearOpMode opMode, String name) {
        return BlocksProgram.of(opMode).isMechanismReady(name);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Where a lift is in inches, or an arm or a turret in degrees.",
            parameterLabels = {"", "name"}, parameterDefaultValues = {"", "lift"})
    public static double position(LinearOpMode opMode, String name) {
        return BlocksProgram.of(opMode).position(name);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "How many turns per minute a launcher makes.", parameterLabels = {"", "name"}, parameterDefaultValues = {"", "launcher"})
    public static double rpm(LinearOpMode opMode, String name) {
        return BlocksProgram.of(opMode).rpm(name);
    }
}
