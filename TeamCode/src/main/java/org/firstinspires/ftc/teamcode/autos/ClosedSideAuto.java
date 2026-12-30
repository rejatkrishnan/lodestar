package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.ftc.LodestarAuto;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.path.Path;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;

/**
 * Starts on the side where your HIVE begins with its lowered opening. That is the far side for red and the
 * audience side for blue.
 *
 * <p>The opening on this side comes up once the HIVE tips, so this auto waits until your partner has tipped it.
 * Ask them before the match when that will be. Your drivers set the time with the dpad between INIT and START.
 *
 * <p>As it stands, it only drives. Fill in the lines marked TODO with your own mechanisms.
 *
 * <p>Every number here is written for RED. {@code alliance.path(...)} turns it around for blue.
 */
public abstract class ClosedSideAuto extends LodestarAuto {

    @Autonomous(name = "RED far side", group = "BIOBUZZ", preselectTeleOp = "Drive RED")
    public static class Red extends ClosedSideAuto {
        public Red() {
            super(Alliance.RED);
        }
    }

    @Autonomous(name = "BLUE audience side", group = "BIOBUZZ", preselectTeleOp = "Drive BLUE")
    public static class Blue extends ClosedSideAuto {
        public Blue() {
            super(Alliance.BLUE);
        }
    }

    // The center of an 18 inch robot with its back against the wall, clear of the FLOWER.
    private static final Pose START = Pose.of(-61.6, -10, 0);
    // Front of the robot in the red LOADING ZONE.
    private static final Pose LOADING = Pose.of(-35, -57, -90);
    // In front of the opening on this side.
    private static final Pose LAUNCH = Pose.of(-44, -12.75, 0);

    private final Alliance alliance;
    private final Robot robot = use(new Robot());

    /** Seconds into autonomous when your partner will have tipped the HIVE. */
    private double partnerTipsBy = 8;

    protected ClosedSideAuto(Alliance alliance) {
        this.alliance = alliance;
    }

    @Override
    protected Pose startPose() {
        return alliance.pose(START);
    }

    @Override
    protected void beforeStart(Telemetry telemetry) {
        if (gamepad1.dpadUpWasPressed()) partnerTipsBy += 0.5;
        if (gamepad1.dpadDownWasPressed() && partnerTipsBy > 0) partnerTipsBy -= 0.5;
        telemetry.addData("Your partner tips the HIVE after this many seconds (dpad up, down)", partnerTipsBy);
    }

    @Override
    protected Command plan() {
        Path toLaunch = alliance.path(Path.from(START).lineTo(LAUNCH).build());

        Path toLoading = alliance.path(Path.from(LAUNCH)
                .curveTo(-44, -36, LOADING.x, LOADING.y).turnTo(-90)
                .build());

        Path backToLaunch = alliance.path(Path.from(LOADING)
                .curveTo(-44, -36, LAUNCH.x, LAUNCH.y).turnTo(0)
                .build());

        return sequence(
                // 1. Go to the launching spot and wait for the HIVE to tip.
                together(robot.drive.follow(toLaunch), waitSeconds(() -> partnerTipsBy)), // TODO: add  .with(robot.launcher.trackDistance(...))
                launch(),

                // 2. Collect more from the LOADING ZONE.
                // TODO: if the intake also feeds the launcher, put  robot.launcher.brake(),  here. Otherwise the next balls fly away at once.
                robot.drive.follow(toLoading), // TODO: add  .with(robot.intake.in())
                waitSeconds(1.0),

                // 3. Launch again.
                robot.drive.follow(backToLaunch), // TODO: add  .with(robot.launcher.trackDistance(...))  again
                launch(),

                // 4. Park.
                robot.drive.follow(toLoading));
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
