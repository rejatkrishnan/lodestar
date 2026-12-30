package org.firstinspires.ftc.teamcode.examples;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.ftc.LodestarAuto;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.path.Path;

/**
 * A whole autonomous for {@link ExampleRobot}, for red on the audience side. It is hidden on the Driver
 * Station because the robot is made up. Run it in the simulator.
 */
@Autonomous(name = "Example auto", group = "Examples")
@Disabled
public class ExampleAuto extends LodestarAuto {
    private static final Pose START = Pose.of(62, -12.75, 180);
    private static final Pose LAUNCH = Pose.of(44, -12.75, 180);
    private static final Pose LOADING = Pose.of(-35, -57, -90);
    private static final Pose LAUNCH_AGAIN = Pose.of(-44, -12.75, 0);

    private final ExampleRobot robot = use(new ExampleRobot());

    @Override
    protected Pose startPose() {
        return START;
    }

    @Override
    protected Command plan() {
        Path toLaunch = Path.from(START).lineTo(LAUNCH).build();

        // Things can happen on the way: put the arm down half way, and start the intake near the end.
        Path toLoading = Path.from(LAUNCH)
                .curveTo(30, -46, 8, -46).turnTo(-90)
                .lineTo(-16, -46).doAt(0.2, robot.arm.to(-10))
                .curveTo(-35, -46, LOADING.x, LOADING.y).doAt(0.3, robot.intake.in())
                .build();

        Path toLaunchAgain = Path.from(LOADING)
                .curveTo(-44, -36, LAUNCH_AGAIN.x, LAUNCH_AGAIN.y).turnTo(0)
                .doAt(0.1, robot.arm.to(60))
                .build();

        Path toPark = Path.from(LAUNCH_AGAIN)
                .curveTo(-44, -36, LOADING.x, LOADING.y).turnTo(-90)
                .build();

        return sequence(
                robot.launcher.spin(robot.launcher.rpmFor(28)),
                robot.drive.follow(toLaunch),
                robot.launch(),

                // The intake also pushes the balls into the launcher. If that still turned, each new ball would fly away at once.
                robot.drive.follow(toLoading).with(robot.launcher.brake()),
                robot.intake.in().timeout(1.0),

                robot.drive.follow(toLaunchAgain).with(robot.launcher.spin(robot.launcher.rpmFor(28))),
                robot.launch(),
                robot.launcher.off(),

                together(
                        robot.drive.follow(toPark),
                        robot.arm.to(0),
                        sequence(robot.lift.to(12), robot.claw.to("open"), robot.claw.to("closed"), robot.lift.to(0))));
    }
}
