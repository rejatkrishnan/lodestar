package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.ftc.LodestarAuto;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.path.Path;
import org.firstinspires.ftc.teamcode.Robot;

/**
 * Starts on the side where your HIVE begins with its raised opening. That is the audience side for red and
 * the far side for blue.
 *
 * <p>As it stands, it only drives. Fill in the lines marked TODO with your own mechanisms.
 *
 * <p>Every number here is written for RED. {@code alliance.path(...)} turns it around for blue.
 */
public abstract class OpenSideAuto extends LodestarAuto {

    @Autonomous(name = "RED audience side", group = "BIOBUZZ", preselectTeleOp = "Drive RED")
    public static class Red extends OpenSideAuto {
        public Red() {
            super(Alliance.RED);
        }
    }

    @Autonomous(name = "BLUE far side", group = "BIOBUZZ", preselectTeleOp = "Drive BLUE")
    public static class Blue extends OpenSideAuto {
        public Blue() {
            super(Alliance.BLUE);
        }
    }

    // The center of an 18 inch robot with its back against the wall, facing the HIVE.
    private static final Pose START = Pose.of(61.6, -12.75, 180);
    // In front of the raised opening.
    private static final Pose LAUNCH = Pose.of(44, -12.75, 180);
    // Front of the robot in the red LOADING ZONE.
    private static final Pose LOADING = Pose.of(-35, -57, -90);
    // In front of the other opening, which is the raised one after the HIVE has tipped.
    private static final Pose LAUNCH_AGAIN = Pose.of(-44, -12.75, 0);

    private final Alliance alliance;
    private final Robot robot = use(new Robot());

    protected OpenSideAuto(Alliance alliance) {
        this.alliance = alliance;
    }

    @Override
    protected Pose startPose() {
        return alliance.pose(START);
    }

    @Override
    protected Command plan() {
        Path toLaunch = alliance.path(Path.from(START).lineTo(LAUNCH).build());

        // Around the HIVE frame, between it and the FLOWER by the wall.
        Path toLoading = alliance.path(Path.from(LAUNCH)
                .curveTo(30, -46, 8, -46).turnTo(-90)
                .lineTo(-16, -46)
                .curveTo(-35, -46, LOADING.x, LOADING.y)
                .build());

        Path toLaunchAgain = alliance.path(Path.from(LOADING)
                .curveTo(-44, -36, LAUNCH_AGAIN.x, LAUNCH_AGAIN.y).turnTo(0)
                .build());

        Path toPark = alliance.path(Path.from(LAUNCH_AGAIN)
                .curveTo(-44, -36, LOADING.x, LOADING.y).turnTo(-90)
                .build());

        return sequence(
                // 1. Launch the 4 POLLEN the robot starts with. That should tip the HIVE.
                robot.drive.follow(toLaunch), // TODO: add  .with(robot.launcher.trackDistance(...))
                launch(),

                // 2. Collect more from the LOADING ZONE.
                // TODO: if the intake also feeds the launcher, put  robot.launcher.brake(),  here. Otherwise the next balls fly away at once.
                robot.drive.follow(toLoading), // TODO: add  .with(robot.intake.in())
                waitSeconds(1.0),

                // 3. Launch into the opening that is up now.
                robot.drive.follow(toLaunchAgain), // TODO: add  .with(robot.launcher.trackDistance(...))  again
                launch(),

                // 4. Park.
                robot.drive.follow(toPark));
    }

    /** TODO: whatever makes your robot launch everything it is holding. */
    private Command launch() {
        return waitSeconds(1.0);
        // For example:
        // return sequence(
        //         waitUntil(robot.launcher::ready).timeout(1.0),
        //         robot.intake.in().timeout(1.5));
    }
}
