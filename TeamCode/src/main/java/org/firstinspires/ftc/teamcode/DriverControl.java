package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.Drive;
import io.github.rejatkrishnan.lodestar.ftc.LodestarTeleOp;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;

/**
 * Driver control. The robot goes on from where autonomous ended, so the buttons that drive to a place or aim
 * at the HIVE work right away.
 *
 * <p>No autonomous before it? Then put the robot down facing away from your wall. With a camera it finds out by
 * itself where it is, as soon as it sees the HIVE.
 */
public abstract class DriverControl extends LodestarTeleOp {

    @TeleOp(name = "Drive RED")
    public static class Red extends DriverControl {
        public Red() {
            super(Alliance.RED);
        }
    }

    @TeleOp(name = "Drive BLUE")
    public static class Blue extends DriverControl {
        public Blue() {
            super(Alliance.BLUE);
        }
    }

    private final Alliance alliance;
    private final Robot robot = use(new Robot());

    protected DriverControl(Alliance alliance) {
        this.alliance = alliance;
    }

    @Override
    protected void bindings() {
        Drive drive = robot.drive;

        // Left stick moves, right stick turns. Up on the stick is always away from your alliance wall.
        driveWith(gamepad1)
                .driverFacing(alliance.driverFacing())
                .speed(() -> gamepad1.left_bumper ? 0.4 : 1.0); // hold the left bumper to go slowly

        // Hold Y: keep driving, but always point at the nearer opening of your HIVE.
        when(() -> gamepad1.y).whileHeld(
                drive.sticks(() -> -gamepad1.left_stick_y, () -> -gamepad1.left_stick_x, () -> 0)
                        .driverFacing(alliance.driverFacing())
                        .aimAt(() -> Biobuzz.hive(alliance, drive.pose().x > 0), 0));

        // Press X: drive to the launching spot, around the HIVE if that is in between. Touch a stick to take over again.
        when(() -> gamepad1.x).onPress(drive.findWayTo(alliance.pose(44, -12.75, 180)));

        // Press BACK with the robot facing away from your wall, if the directions are ever wrong.
        when(() -> gamepad1.back).onPress(() -> drive.setHeading(alliance.driverFacing()));

        // Press down on the D-pad near a wall: the robot lays itself flat against it, and knows its exact place again.
        // Before you use this, write how large your robot really is into size(...) in Robot.java.
        // when(() -> gamepad1.dpad_down).onPress(drive.squareUp());

        // TODO: your mechanisms. For example:
        // when(() -> gamepad1.right_bumper).whileHeld(robot.intake.in());
        // when(() -> gamepad1.a).onPress(robot.claw.to("closed"));
        // when(() -> gamepad1.b).onPress(robot.claw.to("open"));
        // when(() -> gamepad1.right_trigger > 0.5).whileHeld(
        //         robot.launcher.trackDistance(() -> drive.distanceTo(Biobuzz.hive(alliance, drive.pose().x > 0))));
    }
}
