package org.firstinspires.ftc.teamcode.examples;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.ftc.LodestarAuto;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.season.BiobuzzAuto;

/** The autonomous that plans for itself, with the intake, the launcher and the camera of {@link ExampleRobot}. Watch it in the simulator. */
@Autonomous(name = "Example smart auto", group = "Examples")
@Disabled
public class ExampleSmartAuto extends LodestarAuto {
    private final ExampleRobot robot = use(new ExampleRobot());

    @Override
    protected Pose startPose() {
        return Pose.of(62, -12.75, 180);
    }

    @Override
    protected Command plan() {
        return new BiobuzzAuto(robot, Alliance.RED, startPose(), new BiobuzzAuto.Settings());
    }
}
