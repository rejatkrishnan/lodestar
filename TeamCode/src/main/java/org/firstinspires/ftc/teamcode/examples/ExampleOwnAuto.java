package org.firstinspires.ftc.teamcode.examples;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.path.Path;

/**
 * An OpMode as many teams already have one, with init(), loop() and a state machine. It launches, and then parks. Lodestar only needs
 * robot.init(...) and robot.update() in it. The rest can stay as it is.
 */
@Autonomous(name = "Example auto, own OpMode", group = "Examples")
@Disabled
public class ExampleOwnAuto extends OpMode {
    private static final Pose START = Pose.of(62, -12.75, 180);
    private static final Pose LAUNCH = Pose.of(44, -12.75, 180);

    private enum State { DRIVE, LAUNCH, PARK }

    private final ExampleRobot robot = new ExampleRobot();
    private final Path toLaunch = Path.from(START).lineTo(LAUNCH).build();
    private final Path toPark = Path.from(LAUNCH).curveTo(30, -46, 8, -46).turnTo(-90).lineTo(-16, -46).curveTo(-35, -46, -35, -57).build();
    private final ElapsedTime sinceThen = new ElapsedTime();
    private State state = State.DRIVE;

    @Override
    public void init() {
        robot.init(this, START);
    }

    @Override
    public void init_loop() {
        robot.update();
        telemetry.addLine(robot.status()); // says WAIT, and then READY
    }

    @Override
    public void start() {
        robot.run(robot.launcher.spin(2600));
        robot.run(robot.drive.follow(toLaunch));
        next(State.DRIVE);
    }

    @Override
    public void loop() {
        robot.update(); // reads the sensors and moves everything

        switch (state) {
            case DRIVE:
                if (robot.drive.isBusy()) break;
                if (!robot.launcher.ready() && sinceThen.seconds() < 3) break; // don't wait forever if something is broken
                robot.run(robot.intake.in());
                next(State.LAUNCH);
                break;
            case LAUNCH:
                if (sinceThen.seconds() < 0.8) break;
                robot.run(robot.intake.off());
                robot.run(robot.launcher.off());
                robot.run(robot.drive.follow(toPark));
                next(State.PARK);
                break;
            case PARK:
                if (!robot.drive.isBusy()) requestOpModeStop();
                break;
        }
        telemetry.addData("State", state);
        telemetry.addLine(robot.status());
    }

    private void next(State newState) {
        state = newState;
        sinceThen.reset();
    }
}
