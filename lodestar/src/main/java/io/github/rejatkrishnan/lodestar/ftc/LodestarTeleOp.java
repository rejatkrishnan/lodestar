package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.robotcore.hardware.Gamepad;
import io.github.rejatkrishnan.lodestar.Drive;
import io.github.rejatkrishnan.lodestar.command.Button;
import java.util.function.BooleanSupplier;

/**
 * Driver control. Say what each button does.
 *
 * <pre>{@code
 * @TeleOp(name = "Drive")
 * public class DriverControl extends LodestarTeleOp {
 *     private final Robot robot = use(new Robot());
 *
 *     @Override
 *     protected void bindings() {
 *         driveWith(gamepad1);
 *         when(() -> gamepad1.right_bumper).whileHeld(robot.intake.in());
 *         when(() -> gamepad1.a).onPress(robot.claw.to("closed"));
 *         when(() -> gamepad1.y).onPress(robot.drive.goTo(40, -12, 180));
 *     }
 * }
 * }</pre>
 */
public abstract class LodestarTeleOp extends LodestarOpMode {
    /** Says what each button does. Called once, during INIT. */
    protected abstract void bindings();

    /**
     * Drives with a gamepad: left stick moves, right stick turns. It goes back to the driver whenever no
     * other drive command is running. Moving a stick also cancels a drive command the driver started.
     *
     * <p>Up on the stick is away from the red driver, unless you change it with {@code driverFacing}. With plain wheels, up is always
     * where the front of the robot points.
     */
    protected final Drive.StickDrive driveWith(Gamepad gamepad) {
        return robot().driveWith(gamepad);
    }

    /** Watches a button or any other condition. */
    protected final Button when(BooleanSupplier condition) {
        return robot().scheduler().when(condition);
    }

    @Override
    public final void prepare() {
        robot().resume(180); // from where autonomous ended
        robot().scheduler().pauseButtons(true);
        robot().scheduler().holdBack(robot().drive);
        bindings();
    }

    @Override
    public final void begin() {
        robot().scheduler().pauseButtons(false);
        robot().scheduler().holdBack(null);
    }
}
