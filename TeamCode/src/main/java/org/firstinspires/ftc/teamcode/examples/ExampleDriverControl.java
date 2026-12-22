package org.firstinspires.ftc.teamcode.examples;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.ftc.LodestarTeleOp;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;

/** Driver control for {@link ExampleRobot}. Drive it in the simulator with the keyboard. */
@TeleOp(name = "Example driver control", group = "Examples")
@Disabled
public class ExampleDriverControl extends LodestarTeleOp {
    private final ExampleRobot robot = use(new ExampleRobot());

    @Override
    protected void bindings() {
        driveWith(gamepad1);
        when(() -> gamepad1.a).whileHeld(robot.intake.in());
        when(() -> gamepad1.b).toggle(robot.launcher.trackDistance(
                () -> robot.drive.distanceTo(Biobuzz.hive(Alliance.RED, robot.pose().x > 0))));
        when(() -> gamepad1.x).onPress(robot.lift.to(18)).onRelease(robot.lift.to(0));
        when(() -> gamepad1.y).onPress(robot.claw.to("open")).onRelease(robot.claw.to("closed"));
    }
}
