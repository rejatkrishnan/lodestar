package org.firstinspires.ftc.teamcode.race;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import io.github.rejatkrishnan.lodestar.dashboard.Dashboard;
import io.github.rejatkrishnan.lodestar.ftc.FtcHardware;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import java.io.File;
import java.io.IOException;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Robot;

/** Runs Pedro Pathing's own tuner on this robot, and keeps what it has measured for the race. */
@TeleOp(name = "Race 1: Tune Pedro Pathing", group = "Race")
public class TunePedro extends LinearOpMode {
    /** Where the numbers are kept on the robot. */
    static File file() {
        return new File(AppUtil.FIRST_FOLDER, "lodestar/pedro-pathing.properties");
    }

    @Override
    public void runOpMode() throws InterruptedException {
        Robot robot = new Robot();
        try {
            Dashboard.showOpMode("Tune Pedro Pathing");
            robot.connect(new FtcHardware(hardwareMap));
            robot.drive.useCameras(false);
            robot.drive.setPose(Pose.ZERO);
            while (opModeInInit()) {
                boolean ready = robot.loopBeforeStart(true);
                telemetry.addLine("Put the robot in the middle of a clear strip, 4 tiles long and 2 tiles wide. It has to look along"
                        + " the strip.");
                telemetry.addLine("It will drive by itself for two minutes, often at full power. Press STOP to end it at any time.");
                if (robot.tuning().hardestPush() < 1000) {
                    telemetry.addLine("Careful: this robot can lift its wheels, and this tuner drives and brakes as hard as it can.");
                }
                telemetry.addLine();
                telemetry.addLine(robot.notReady() != null ? robot.notReady() : ready ? "READY. Press START when everyone is clear."
                        : "WAIT. Hands off the robot, so that its gyro can calibrate.");
                telemetry.update();
            }
            if (isStopRequested() || robot.notReady() != null) return;
            robot.drive.setPose(Pose.ZERO);
            robot.started(true);
            while (opModeIsActive() && robot.isCalibrating()) robot.loop();

            PedroTuning tuning = PedroTuning.measure(robot, this::idle, () -> !opModeIsActive(), step -> {
                telemetry.addLine("Pedro Pathing's tuner is measuring: " + step);
                telemetry.update();
            });
            tuning.save(file());
            telemetry.addLine("DONE. The result is saved on the robot.");
            telemetry.addLine("Next: run \"Race 2\".");
        } catch (IOException | IllegalStateException e) {
            telemetry.addLine("TUNING STOPPED");
            telemetry.addLine(e.getMessage());
        } finally {
            robot.close();
        }
        telemetry.update();
        while (opModeIsActive()) idle();
    }
}
