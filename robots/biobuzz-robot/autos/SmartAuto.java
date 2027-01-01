package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.ftc.LodestarAuto;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.season.BiobuzzAuto;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;

/**
 * Plans the whole autonomous by itself: tips the HIVE as often as it can, goes around other robots, reacts to misses, and parks. It uses the
 * launcher, the intake and the cameras in Robot.java, and only drives while there are none. See docs/smart-auto.md.
 */
public abstract class SmartAuto extends LodestarAuto {

    /** What only you know about your robot. The rest needs no changes. */
    private static BiobuzzAuto.Settings settings() {
        BiobuzzAuto.Settings s = new BiobuzzAuto.Settings();
        s.accuracy = 0.85;       // share of launched balls that go in. Launch 20 and count.
        s.gardenBalls = 4;       // 0 if your partner takes the POLLEN in the corner
        s.gardenAlongTheWall = true; // as in CORNER RED: along the wall, one ball after the other
        s.gardenSeconds = 1;     // then it pushes against the wall for so long, so that the last ball gets in
        s.secondsPerBall = 1.3;  // about how long its launch order takes. After the first launch it goes by what it has measured
        s.firstFlowerBalls = 0;  // 4 if your robot can take POLLEN from a FLOWER. This one is on the side whose opening starts up.
        s.secondFlowerBalls = 0; // and this one on the other side
        s.launcherAtBack = false;
        s.intakeAtBack = false;
        return s;
    }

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
        // The back of the robot is against the wall, and it faces the HIVE. On the closed side it has to stay clear of the FLOWER.
        double x = 70.6 - robot.length() / 2;
        return alliance.pose(openSide ? Pose.of(x, -12.75, 180) : Pose.of(-x, -10, 0));
    }

    @Override
    protected Command plan() {
        robot.readyToCollect(); // for loading: all 4 balls go behind the closed stop
        auto = new BiobuzzAuto(robot, alliance, startPose(), settings());
        return auto;
    }

    @Override
    protected void show(Telemetry telemetry) {
        if (auto != null) telemetry.addLine(auto.status());
    }
}
