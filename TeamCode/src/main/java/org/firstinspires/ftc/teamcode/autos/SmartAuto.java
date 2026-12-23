package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.ftc.LodestarAuto;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.season.BiobuzzAuto;
import java.util.function.DoubleSupplier;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;

/**
 * Plans the whole autonomous by itself: tips the HIVE as often as it can, goes around other robots, reacts to
 * misses, and parks. See docs/smart-auto.md.
 *
 * <p>Fill in the three TODOs with your mechanisms, and check the numbers in {@link #settings}. As it stands, it
 * drives everywhere and only waits where it should collect and launch.
 */
public abstract class SmartAuto extends LodestarAuto implements BiobuzzAuto.Mechanisms {

    @Autonomous(name = "SMART RED audience side", group = "BIOBUZZ smart", preselectTeleOp = "Drive RED")
    public static class RedOpen extends SmartAuto {
        public RedOpen() {
            super(Alliance.RED, true);
        }
    }

    @Autonomous(name = "SMART RED far side", group = "BIOBUZZ smart", preselectTeleOp = "Drive RED")
    public static class RedClosed extends SmartAuto {
        public RedClosed() {
            super(Alliance.RED, false);
        }
    }

    @Autonomous(name = "SMART BLUE far side", group = "BIOBUZZ smart", preselectTeleOp = "Drive BLUE")
    public static class BlueOpen extends SmartAuto {
        public BlueOpen() {
            super(Alliance.BLUE, true);
        }
    }

    @Autonomous(name = "SMART BLUE audience side", group = "BIOBUZZ smart", preselectTeleOp = "Drive BLUE")
    public static class BlueClosed extends SmartAuto {
        public BlueClosed() {
            super(Alliance.BLUE, false);
        }
    }

    // ---- 1. Your mechanisms ------------------------------------------------------------------------------------

    /** Takes balls in until it is stopped. */
    @Override
    public Command collect() {
        return waitSeconds(9); // TODO: return robot.intake.in();
    }

    /** Gets the launcher up to speed while the robot is still driving. */
    @Override
    public Command getReady(DoubleSupplier inchesToHive) {
        return waitSeconds(0); // TODO: return robot.launcher.trackDistance(inchesToHive);
    }

    /** Launches this many balls, then finishes. */
    @Override
    public Command launch(int balls) {
        return waitSeconds(0.35 * balls);
        // TODO:
        // return sequence(
        //         waitUntil(robot.launcher::ready).timeout(0.8),
        //         robot.feeder.in().timeout(0.35 * balls));
    }

    // ---- 2. Your robot and your partner --------------------------------------------------------------------------

    private static BiobuzzAuto.Settings settings(boolean openSide) {
        BiobuzzAuto.Settings s = new BiobuzzAuto.Settings();
        s.accuracy = 0.85;          // share of launched balls that go in. Count 20 shots.
        s.launchFrom = 27.5;        // inches from the HIVE's opening to the middle of the robot
        s.secondsPerBall = 0.35;
        s.gardenSeconds = 0.6;      // time to pick up 4 from the GARDEN, once there
        s.flowerSeconds = 1.2;      // time to pull 4 out of a FLOWER, once there
        s.launcherAtBack = false;
        s.intakeAtBack = false;

        // Set to 0 what your robot cannot pick up, or what your partner takes.
        s.gardenBalls = 4;
        s.firstFlowerBalls = 4;     // on the side where your HIVE starts with its opening up
        s.secondFlowerBalls = 4;

        s.seesHive = false;         // true when a camera reads the AprilTags on the HIVE from the launching spots
        s.parkBesidePartner = false;
        // Only for a partner that tips the HIVE first in almost every match: this robot then leaves the first tip
        // to it. If the partner fails, that costs a lot. See docs/smart-auto.md.
        // s.partnerTipsAt = 5;     // seconds after the start when that tip is over
        // s.partnerTipChance = 0.9;
        return s;
    }

    // ---- The rest needs no changes -------------------------------------------------------------------------------

    private final Alliance alliance;
    private final boolean openSide;
    private final Robot robot = use(new Robot());
    private BiobuzzAuto auto;

    protected SmartAuto(Alliance alliance, boolean openSide) {
        this.alliance = alliance;
        this.openSide = openSide;
    }

    @Override
    protected Pose startPose() {
        // The back of the robot is against the wall, and it faces the HIVE. On the closed side it has to stay
        // clear of the FLOWER.
        double x = 70.6 - robot.length() / 2;
        return alliance.pose(openSide ? Pose.of(x, -12.75, 180) : Pose.of(-x, -10, 0));
    }

    @Override
    protected Command plan() {
        auto = new BiobuzzAuto(robot, alliance, startPose(), this, settings(openSide));
        // Working out the routes takes a few seconds on a Control Hub. INIT is the time for it.
        while (!auto.isReady() && !isStopRequested()) sleep(20);
        return auto;
    }

    @Override
    protected void show(Telemetry telemetry) {
        if (auto != null) telemetry.addLine(auto.status());
    }
}
