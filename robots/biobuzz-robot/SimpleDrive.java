package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.ftc.LodestarTeleOp;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Driver control with nothing but the intake and the flywheel. It never moves the stop (servoGate) or the pusher (pushServo), and both may be
 * unplugged or missing from the robot configuration.
 *
 * <p>Hold the left trigger for the intake and the right trigger for the flywheel, each on its own or both together. The sticks drive.
 */
public abstract class SimpleDrive extends LodestarTeleOp {

    @TeleOp(name = "Simple Drive RED")
    public static class Red extends SimpleDrive {
        public Red() {
            super(Alliance.RED);
        }
    }

    @TeleOp(name = "Simple Drive BLUE")
    public static class Blue extends SimpleDrive {
        public Blue() {
            super(Alliance.BLUE);
        }
    }

    /** So far a trigger has to be pressed. */
    private static final double PRESSED = 0.3;

    private final Alliance alliance;
    private final Robot robot = use(new Robot());

    protected SimpleDrive(Alliance alliance) {
        this.alliance = alliance;
    }

    @Override
    protected void bindings() {
        // Don't use robot.collect(), robot.launch(...) or robot.readyToCollect() here: they move the two servos.

        // Left stick moves, right stick turns. Up is away from your alliance wall. Hold the left bumper to go slowly.
        driveWith(gamepad1)
                .driverFacing(alliance.driverFacing())
                .speed(() -> gamepad1.left_bumper ? 0.4 : 1.0);

        // Hold the left trigger: intake. Hold the right trigger: flywheel.
        when(() -> gamepad1.left_trigger > PRESSED).whileHeld(robot.intake.in());
        when(() -> gamepad1.right_trigger > PRESSED).whileHeld(robot.spinLauncher(this::launchRpm));

        // Hold down on the D-pad: the intake turns backward, for a ball that is stuck. It comes before the left trigger.
        when(() -> gamepad1.dpad_down).whileHeld(robot.intake.out());

        // Press BACK with the robot facing away from your wall, if the directions are ever wrong.
        when(() -> gamepad1.back).onPress(() -> robot.drive.setHeading(alliance.driverFacing()));

        // Second gamepad, D-pad up and down: 50 RPM faster or slower. The robot remembers it, also for the other programs.
        when(() -> gamepad2.dpad_up).onPress(() -> correct(50));
        when(() -> gamepad2.dpad_down).onPress(() -> correct(-50));

        // Three short buzzes: the flywheel was stuck or too slow, so its power is off. Let go of the trigger and press it again.
        when(robot::launcherStuck).onPress(() -> robot.buzz(3));
    }

    private double launchRpm() {
        return robot.launcher.rpmFor(Robot.LAUNCH_FROM);
    }

    private void correct(double rpm) {
        robot.launcher.correct(rpm);
        robot.saveNumbers(robot.launcher);
    }

    @Override
    protected void show(Telemetry telemetry) {
        telemetry.addLine("Left trigger: intake   Right trigger: flywheel   D-pad down: push balls out");
        telemetry.addData("FLYWHEEL", "%.0f of %.0f RPM%s", robot.launcher.rpm(), launchRpm(), robot.launcherReady() ? ", READY" : "");
        if (robot.launcherStuck()) telemetry.addLine("FLYWHEEL STUCK OR TOO SLOW: its power is off. Let go of the trigger and press it again.");
    }
}
