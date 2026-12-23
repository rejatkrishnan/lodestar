package org.firstinspires.ftc.teamcode.examples;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.ftc.LodestarAuto;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.season.BiobuzzAuto;
import java.util.function.DoubleSupplier;

/** The autonomous that plans for itself, filled in for {@link ExampleRobot}. Watch it in the simulator. */
@Autonomous(name = "Example smart auto", group = "Examples")
@Disabled
public class ExampleSmartAuto extends LodestarAuto implements BiobuzzAuto.Mechanisms {
    private final ExampleRobot robot = use(new ExampleRobot());

    @Override
    protected Pose startPose() {
        return Pose.of(62, -12.75, 180);
    }

    @Override
    protected Command plan() {
        return new BiobuzzAuto(robot, Alliance.RED, startPose(), this, new BiobuzzAuto.Settings());
    }

    @Override
    public Command collect() {
        return robot.intake.in();
    }

    @Override
    public Command getReady(DoubleSupplier inchesToHive) {
        return robot.launcher.trackDistance(inchesToHive);
    }

    @Override
    public Command launch(int balls) {
        return sequence(waitUntil(robot.launcher::ready).timeout(0.8), robot.intake.in().timeout(0.35 * balls));
    }
}
