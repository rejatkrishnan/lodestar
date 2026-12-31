package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.Drive;
import io.github.rejatkrishnan.lodestar.ftc.LodestarTeleOp;
import io.github.rejatkrishnan.lodestar.season.Teleport;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Driver control. Pick up balls and press X. The robot drives to the opening of the HIVE that is up, launches, and the sticks are yours again.
 * With a webcam that sees the floor, it also picks up the balls by itself. See docs/teleport.md.
 *
 * <p>The robot goes on from where autonomous ended. No autonomous before it? Then put it into the corner at your left hand, its back against
 * your wall, and hold BACK for a second.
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
    private Teleport teleport;

    protected DriverControl(Alliance alliance) {
        this.alliance = alliance;
    }

    @Override
    protected void bindings() {
        Drive drive = robot.drive;
        teleport = new Teleport(robot, alliance);

        // Left stick moves, right stick turns. Up on the stick is always away from your alliance wall.
        driveWith(gamepad1)
                .driverFacing(alliance.driverFacing())
                .brakesForObstacles() // right before the frame of the HIVE and the FLOWERs, it slows down to a crawl
                .speed(() -> gamepad1.left_bumper ? 0.4 : 1.0); // hold the left bumper to go slowly

        // Press X: drive to the opening of the HIVE that is up, and launch. Touch a stick to take over again.
        // The robot stops for other robots that its camera sees, or goes around them.
        when(() -> gamepad1.x).onPress(teleport.safe());

        // Press B: the same at full speed, and it pushes other robots aside.
        when(() -> gamepad1.b).onPress(teleport.aggressive());

        // Press A: back to where you have pressed X or B, for the next balls.
        when(() -> gamepad1.a).onPress(teleport.back());

        // Left trigger: the last thing in a match. The robot launches the balls that it has, and parks in the LOADING ZONE.
        // The gamepad buzzes four times when it is time for that.
        when(() -> gamepad1.left_trigger > 0.5).onPress(teleport.finish());

        // Hold the right bumper: the intake runs. With a webcam that sees the floor, the robot also drives over the balls by itself, until 4 are in.
        // Let go of the sticks first. Push one, and you steer again.
        when(() -> gamepad1.right_bumper).whileHeld(teleport.collect());

        // Hold the right trigger: it picks up balls and launches them, again and again, and parks in time at the end. This needs the webcam.
        when(() -> gamepad1.right_trigger > 0.5).whileHeld(teleport.cycles());

        // Left and right on the D-pad: this opening is up now, as you see it. You only need that if no camera looks at the HIVE.
        when(() -> gamepad1.dpad_left).onPress(teleport::leftIsUp);
        when(() -> gamepad1.dpad_right).onPress(teleport::rightIsUp);

        // Hold up on the D-pad for a second: from now on, the robot launches from where it is standing.
        when(() -> gamepad1.dpad_up).whileHeld(teleport.learnsThisPlace());

        // Do the balls fall short? Press up on the second gamepad's D-pad, and the launcher turns 50 RPM faster. Do they fly too far? Press down.
        // The robot remembers it, so nobody has to write that into the code.
        when(() -> gamepad2.dpad_up).onPress(teleport::launchFaster);
        when(() -> gamepad2.dpad_down).onPress(teleport::launchSlower);

        // Hold Y: keep driving, but always point at the opening that is up.
        when(() -> gamepad1.y).whileHeld(
                drive.sticks(() -> -gamepad1.left_stick_y, () -> -gamepad1.left_stick_x, () -> 0)
                        .driverFacing(alliance.driverFacing())
                        .brakesForObstacles()
                        .aimAt(teleport::opening, 0));

        // Press BACK with the robot facing away from your wall, if the directions are ever wrong.
        // Hold it for a second in the corner at your left hand, and the robot knows its place, too.
        when(() -> gamepad1.back)
                .onPress(() -> drive.setHeading(alliance.driverFacing()))
                .whileHeld(teleport.isInTheCorner());

        // Press down on the D-pad near a wall: the robot lays itself flat against it, and knows its exact place again.
        // Before you use this, write how large your robot really is into size(...) in Robot.java.
        // when(() -> gamepad1.dpad_down).onPress(drive.squareUp());

        // TODO: your other mechanisms. For example:
        // when(() -> gamepad2.right_bumper).whileHeld(robot.intake.out());
        // when(() -> gamepad2.a).onPress(robot.claw.to("closed"));
        // when(() -> gamepad2.b).onPress(robot.claw.to("open"));
        // when(() -> gamepad2.right_trigger > 0.5).whileHeld(
        //         robot.launcher.trackDistance(() -> drive.distanceTo(teleport.opening())));
    }

    @Override
    protected void show(Telemetry telemetry) {
        if (teleport != null) telemetry.addLine(teleport.status());
    }
}
