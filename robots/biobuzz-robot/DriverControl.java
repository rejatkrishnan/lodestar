package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.Drive;
import io.github.rejatkrishnan.lodestar.ftc.LodestarTeleOp;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.season.Hives;
import io.github.rejatkrishnan.lodestar.season.Teleport;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Driver control. Hold the right bumper to pick up 4 balls, and press B. The robot drives to the opening of the HIVE that is up, launches all 4, and
 * the sticks are yours again. Move a stick to take over at any time. All buttons are in README.md.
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

    /** When the opening that it launches into hasn't been seen up for so many seconds, no ball goes. After so many, the HIVE has tipped. */
    private static final double GONE = 0.2, GONE_FOR_GOOD = 0.9;

    private final Alliance alliance;
    private final Robot robot = use(new Robot());
    private final HiveWatch hive;
    private Teleport teleport;
    private boolean begun, watches, saidAudience, hasSaid;
    private double launchingSince = Double.NaN;
    private double quarter; // the heading that the right stick's button holds

    protected DriverControl(Alliance alliance) {
        this.alliance = alliance;
        hive = new HiveWatch(robot, alliance);
    }

    @Override
    protected void bindings() {
        Drive drive = robot.drive;
        teleport = new Teleport(robot, alliance);

        // ---- First gamepad: driving ----------------------------------------------------------------------------------

        // Left stick moves, right stick turns. Up on the stick is always away from your alliance wall.
        driveWith(gamepad1)
                .driverFacing(alliance.driverFacing())
                .brakesForObstacles() // right before the frame of the HIVE and the FLOWERs, it slows down to a crawl
                .speed(this::speed); // hold the left bumper to go slowly

        // Hold Y: keep driving, but always point at the opening that is up.
        when(() -> gamepad1.y).whileHeld(sticks().aimAt(teleport::opening, 0));

        // Hold the right stick down: keep driving, but stay square to the walls. It takes the closest quarter turn, for the balls along a wall.
        when(() -> gamepad1.right_stick_button)
                .onPress(() -> quarter = Math.PI / 2 * Math.round(drive.pose().heading / (Math.PI / 2)))
                .whileHeld(sticks().aimAt(this::farAhead, 0));

        // ---- First gamepad: balls ------------------------------------------------------------------------------------

        // Hold the right bumper: collect. The pusher goes down and the stop closes first. Let go once 4 balls are in: pressing them against the
        // closed stop for long damages it. Then the intake holds them gently for a moment, so that none falls out.
        when(() -> gamepad1.right_bumper).whileHeld(robot.collect()).onRelease(robot.holdBalls());

        // Press B: THE button. Drives to the opening of the HIVE that is up, launches all 4, and gives the sticks back with a long buzz.
        // It goes at full speed and pushes other robots aside. Touch a stick to take over.
        when(() -> gamepad1.b).onPress(teleport.aggressive());

        // Press X: the same, but careful. Without a camera that sees the floor, that only means half speed.
        when(() -> gamepad1.x).onPress(teleport.safe());

        // Press A: back to where you have pressed B or X, for the next balls.
        when(() -> gamepad1.a).onPress(teleport.back());

        // Left trigger: the last thing in a match. The robot launches the balls that it has, and parks in the LOADING ZONE.
        // The gamepad buzzes four times when it is time for that.
        when(() -> gamepad1.left_trigger > 0.5).onPress(teleport.finish());

        // Hold the right trigger: launch from here, without driving anywhere. For that, the front bumper has to be 28 inches from the opening.
        // Hold Y as well, and the robot also points at the opening.
        when(() -> gamepad1.right_trigger > 0.5).whileHeld(robot.launchFromHere(this::inchesToOpening));

        // Hold down on the D-pad: the intake pushes balls out again, for example when one is stuck.
        when(() -> gamepad1.dpad_down).whileHeld(robot.intake.out());

        // Left and right on the D-pad: this opening is up now, as you see it. Only needed if the camera doesn't see the HIVE.
        when(() -> gamepad1.dpad_left).onPress(teleport::leftIsUp);
        when(() -> gamepad1.dpad_right).onPress(teleport::rightIsUp);

        // ---- First gamepad: where the robot is -----------------------------------------------------------------------

        // Hold up on the D-pad for a second: from now on, the robot launches from where it is standing.
        when(() -> gamepad1.dpad_up).whileHeld(teleport.learnsThisPlace());

        // Press BACK with the robot facing away from your wall, if the directions are ever wrong.
        // Hold it for a second in the corner at your left hand, and the robot knows its place, too.
        when(() -> gamepad1.back)
                .onPress(() -> drive.setHeading(alliance.driverFacing()))
                .whileHeld(teleport.isInTheCorner());

        // ---- Second gamepad ------------------------------------------------------------------------------------------

        // Do the balls fall short? Press up, and the launcher turns 50 RPM faster. Do they fly too far? Press down. The robot remembers it.
        when(() -> gamepad2.dpad_up).onPress(teleport::launchFaster);
        when(() -> gamepad2.dpad_down).onPress(teleport::launchSlower);

        // Hold A at the launch place: the last ball is still in the robot, so the pusher comes up once more.
        when(() -> gamepad2.a).whileHeld(robot.pushAgain(this::inchesToOpening));

        // Y near a wall: the robot lays itself flat against it, and knows its exact place again.
        when(() -> gamepad2.y).onPress(drive.squareUp());

        // ---- What the robot does by itself ---------------------------------------------------------------------------

        // Three short buzzes: the flywheel has stopped because it is stuck or too slow.
        when(robot::launcherStuck).onPress(() -> robot.buzz(3));
        // While the HIVE seems to tip, no ball goes.
        robot.holdsBalls = () -> watches && isLaunching() && seenUp() < GONE_FOR_GOOD + 1 && seenUp() > GONE;
    }

    private Drive.StickDrive sticks() {
        return robot.drive.sticks(() -> -gamepad1.left_stick_y, () -> -gamepad1.left_stick_x, () -> 0)
                .driverFacing(alliance.driverFacing())
                .brakesForObstacles()
                .speed(this::speed);
    }

    private double speed() {
        return gamepad1.left_bumper ? 0.4 : 1.0;
    }

    /** A point far away in the direction that the robot has to hold. */
    private Vec2 farAhead() {
        Pose here = robot.pose();
        return new Vec2(here.x + 10000 * Math.cos(quarter), here.y + 10000 * Math.sin(quarter));
    }

    private double inchesToOpening() {
        return robot.drive.distanceTo(teleport.opening());
    }

    /** So many seconds ago, the camera saw the opening up into which the robot launches. */
    private double seenUp() {
        return hive.sinceUp(Hives.of(robot).audienceIsOpen(alliance));
    }

    /** It launches, and the camera has seen the opening up since it began. */
    private boolean isLaunching() {
        return !Double.isNaN(launchingSince) && seenUp() < robot.secondsSinceStart() - launchingSince;
    }

    @Override
    protected void everyLoop() {
        // Only now, after START: between autonomous and driver control, no servo may move.
        if (!begun) {
            robot.readyToCollect();
            watches = hive.goesOn();
        }
        begun = true;
        if (knowsItsCamera()) watches = false;
        if (watches) watchTheHive();
    }

    /** Once the robot has found out where its camera sits, it knows from it by itself how the HIVE stands. */
    private boolean knowsItsCamera() {
        return !robot.drive.cameras().isEmpty() && robot.drive.cameras().get(0).mount().measured;
    }

    /** Tells the robot which opening is up. Only when that changes, so that left and right on the D-pad still count if the camera is wrong. */
    private void watchTheHive() {
        hive.look();
        if (!robot.isLaunching()) launchingSince = Double.NaN;
        else if (Double.isNaN(launchingSince)) launchingSince = robot.secondsSinceStart();
        boolean red = alliance == Alliance.RED;
        if (hive.isSure()) {
            boolean audience = hive.hasTipped() != red;
            if (!hasSaid || audience != saidAudience) Hives.of(robot).leans(alliance, audience);
            hasSaid = true;
            saidAudience = audience;
        } else if (isLaunching() && seenUp() > GONE_FOR_GOOD) {
            saidAudience = !Hives.of(robot).audienceIsOpen(alliance);
            hasSaid = true;
            Hives.of(robot).leans(alliance, saidAudience);
            launchingSince = Double.NaN;
        }
    }

    @Override
    protected void show(Telemetry telemetry) {
        if (teleport != null) telemetry.addLine(teleport.status());
        telemetry.addLine(watches || knowsItsCamera() ? "The camera watches your HIVE."
                : "The camera doesn't tell which opening is up. D-pad left or right says it.");
        telemetry.addData("FLYWHEEL", robot.speedReport());
        if (robot.launcherStuck()) telemetry.addLine("FLYWHEEL STUCK OR TOO SLOW: its power is off. Look for a jam, a loose wire or a low battery.");
    }
}
