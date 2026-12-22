package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManager;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.TagCamera;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.tuning.AutoTuner;
import io.github.rejatkrishnan.lodestar.tuning.CameraCalibrator;
import java.util.function.Supplier;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta;

/**
 * The tuning programs, which appear on the Driver Station under "Lodestar". Add them to a project once:
 *
 * <pre>{@code
 * public class Tuning {
 *     @OpModeRegistrar
 *     public static void register(OpModeManager manager) {
 *         TuningOpModes.register(manager, Robot::new);
 *     }
 * }
 * }</pre>
 */
public final class TuningOpModes {
    private static Supplier<? extends LodestarRobot> maker;

    private TuningOpModes() {}

    /** Adds the tuning programs to the Driver Station's list. */
    public static void register(OpModeManager manager, Supplier<? extends LodestarRobot> robot) {
        maker = robot;
        manager.register(meta("Lodestar 1: Auto Tune"), AutoTune.class);
        manager.register(meta("Lodestar 2: Test Drive"), TestDrive.class);
        manager.register(meta("Lodestar 3: Test Path"), TestPath.class);
        manager.register(meta("Lodestar 4: Calibrate Camera"), CalibrateCamera.class);
    }

    private static OpModeMeta meta(String name) {
        return new OpModeMeta.Builder()
                .setName(name).setGroup("Lodestar").setFlavor(OpModeMeta.Flavor.TELEOP).build();
    }

    private static LodestarRobot newRobot() {
        if (maker == null) throw new IllegalStateException("TuningOpModes.register(...) was never called.");
        return maker.get();
    }

    /** Measures the robot and saves the result. */
    public static final class AutoTune extends LinearOpMode {
        @Override
        public void runOpMode() {
            LodestarRobot robot = newRobot();
            try {
                robot.connect(new FtcHardware(hardwareMap));
                robot.drive.useCameras(false);
                telemetry.addLine("AUTO TUNE");
                telemetry.addLine();
                telemetry.addLine("Put the robot in the middle of a clear area 3 tiles by 3 tiles.");
                telemetry.addLine("It will drive by itself for about a minute. Press STOP to end it at any time.");
                telemetry.addLine();
                telemetry.addData("Battery", "%.1f V%s", robot.drive.voltage(),
                        robot.drive.voltage() < 12.3 ? "  (charge it first for the best result)" : "");
                telemetry.addLine("Press START when everyone is clear.");
                telemetry.update();
                waitForStart();
                if (isStopRequested()) return;

                AutoTuner tuner = new AutoTuner(robot);
                String shown = "";
                try {
                    while (opModeIsActive() && !tuner.step()) {
                        if (!tuner.label().equals(shown)) {
                            shown = tuner.label();
                            telemetry.addData("Tuning", "%d%%", Math.round(100 * tuner.progress()));
                            telemetry.addLine(shown);
                            telemetry.update();
                        }
                    }
                } finally {
                    tuner.stop();
                }
                if (!opModeIsActive()) return;

                if (tuner.problem() != null) {
                    telemetry.addLine("TUNING STOPPED");
                    telemetry.addLine();
                    telemetry.addLine(tuner.problem());
                } else {
                    robot.saveCalibration(tuner.result());
                    telemetry.addLine("DONE. The result is saved on the robot.");
                    telemetry.addLine();
                    for (String line : tuner.summary()) telemetry.addLine(line);
                    telemetry.addLine();
                    telemetry.addLine("Next: run \"Lodestar 2: Test Drive\".");
                }
                telemetry.update();
                while (opModeIsActive()) idle();
            } finally {
                robot.close();
            }
        }
    }

    /** Drives by hand and shows the position, to check that it is right. */
    public static final class TestDrive extends LodestarTeleOp {
        private final LodestarRobot robot = use(newRobot());

        @Override
        protected void bindings() {
            robot.drive.setPose(Pose.of(0, 0, 90));
            driveWith(gamepad1);
            when(() -> gamepad1.a).onPress(robot.drive.goTo(0, 0, 90));
            when(() -> gamepad1.b).onPress(() -> robot.drive.setPose(Pose.of(0, 0, 90)));
            when(() -> gamepad1.x).whileHeld(robot.drive.holdPosition());
        }

        @Override
        protected void show(Telemetry telemetry) {
            telemetry.addLine("Left stick moves, right stick turns. Up on the stick is away from you.");
            telemetry.addLine("A: drive back to where it started   B: call this spot the start   X: hold still");
            telemetry.addLine();
            telemetry.addLine("Push it 48 inches forward by hand. y should go up by 48.");
        }
    }

    /** Drives a path out and back, over and over, and shows how closely it follows. */
    public static final class TestPath extends LodestarAuto {
        private final LodestarRobot robot = use(newRobot());
        private double worst, worstHeading, end;
        private int laps;

        @Override
        protected Pose startPose() {
            return Pose.of(0, 0, 90);
        }

        @Override
        protected Command plan() {
            robot.drive.useCameras(false);
            Path out = Path.from(startPose()).curveTo(0, 24, 24, 24).lineTo(44, 24).turnTo(180).build();
            Path back = Path.from(out.end()).lineTo(24, 24).curveTo(0, 24, 0, 0).turnTo(90).build();
            return sequence(
                    robot.drive.follow(out), run(() -> measure(out)), waitSeconds(0.4),
                    robot.drive.follow(back), run(() -> measure(back)), waitSeconds(0.4),
                    run(() -> laps++)).repeatedly();
        }

        private void measure(Path path) {
            end = robot.pose().distanceTo(path.end());
        }

        @Override
        protected void everyLoop() {
            if (robot.drive.follower().distanceRemaining() > 0) {
                worst = Math.max(worst, Math.abs(robot.drive.follower().positionError()));
                worstHeading = Math.max(worstHeading, Math.abs(robot.drive.follower().headingErrorDegrees()));
            }
            if (gamepad1.b) worst = worstHeading = 0;
        }

        @Override
        protected void show(Telemetry telemetry) {
            telemetry.addLine("Needs 5 feet to the right and 3 feet ahead. B: start measuring again.");
            telemetry.addData("Laps", laps);
            telemetry.addData("Furthest from the path", "%.2f in", worst);
            telemetry.addData("Furthest from the heading", "%.1f deg", worstHeading);
            telemetry.addData("Last stop was off by", "%.2f in", end);
        }
    }

    /** Measures exactly where a camera points, by looking at a tag while the robot moves. */
    public static final class CalibrateCamera extends LinearOpMode {
        @Override
        public void runOpMode() {
            LodestarRobot robot = newRobot();
            try {
                robot.connect(new FtcHardware(hardwareMap));
                robot.drive.useCameras(false);
                if (robot.drive.cameras().isEmpty()) {
                    telemetry.addLine("Robot.java has no camera. Add webcam(...) or limelight(...) first.");
                    telemetry.update();
                    waitForStart();
                    return;
                }
                int chosen = 0;
                boolean was = false;
                while (opModeInInit()) {
                    robot.loop();
                    if (gamepad1.a && !was) chosen = (chosen + 1) % robot.drive.cameras().size();
                    was = gamepad1.a;
                    telemetry.addLine("Put the robot 3 to 4 feet from a tag, with the tag near the middle of the view");
                    telemetry.addLine("and 2 feet of space all around. It will move and turn by itself.");
                    telemetry.addData("Camera (A: next)", robot.drive.cameras().get(chosen).name());
                    telemetry.addData("Tags in view", robot.drive.tagsInView());
                    telemetry.update();
                }
                if (isStopRequested()) return;
                TagCamera camera = robot.drive.cameras().get(chosen);
                CameraCalibrator calibrator = new CameraCalibrator(robot, camera);
                robot.run(calibrator.moves());
                while (opModeIsActive() && !calibrator.isFinished()) {
                    robot.loop();
                    calibrator.look();
                    telemetry.addData("Pictures used", calibrator.count());
                    telemetry.update();
                }
                if (!opModeIsActive()) return;
                CameraMount found = calibrator.solve();
                if (found == null) {
                    telemetry.addLine(calibrator.problem());
                } else {
                    robot.saveCalibration(robot.calibration().withCamera(camera.name(), found));
                    telemetry.addLine("DONE. The result is saved on the robot.");
                    telemetry.addLine(found.toString());
                    telemetry.addData("Typical error", "%.2f in", calibrator.error());
                }
                telemetry.update();
                while (opModeIsActive()) idle();
            } finally {
                robot.close();
            }
        }
    }
}
