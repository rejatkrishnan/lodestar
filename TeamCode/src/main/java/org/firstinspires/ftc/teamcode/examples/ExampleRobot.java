package org.firstinspires.ftc.teamcode.examples;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Commands;
import io.github.rejatkrishnan.lodestar.dashboard.Live;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.PositionMotor;
import io.github.rejatkrishnan.lodestar.mechanism.Positions;
import io.github.rejatkrishnan.lodestar.mechanism.Roller;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;

/**
 * A made-up robot with one of everything, to copy from. Run it on your computer with the simulator, and
 * watch every part move on the dashboard.
 */
public class ExampleRobot extends LodestarRobot {
    public final Roller intake = add(new Roller("intake"));

    public final Flywheel launcher = add(new Flywheel("launcher")
            .maxRpm(6000)
            .shot(28, 2600)     // 28 inches from the HIVE, spin at 2600 RPM
            .shot(60, 3300));

    public final PositionMotor lift = add(new PositionMotor("lift")
            .ticksPerUnit(120)  // encoder ticks per inch
            .limits(0, 22)
            .speed(30, 120)     // inches per second, inches per second squared
            .gravity(0.10));

    public final PositionMotor arm = add(new PositionMotor("arm")
            .ticksPerUnit(8)    // encoder ticks per degree
            .limits(-20, 110)
            .speed(200, 700)
            .armGravity(0.12));

    public final Positions claw = add(new Positions("claw").at("open", 0.20).at("closed", 0.55).startAt("closed"));

    /** A number of your own. It shows up on the dashboard, where you can change it while the robot runs. */
    @Live(min = 0, max = 2, note = "Seconds the intake pushes POLLEN into the launcher")
    public double feedTime = 0.8;

    public ExampleRobot() {
        motors("frontLeft", "frontRight", "backLeft", "backRight");
        pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
        webcam("Webcam 1", CameraMount.at(7, 0, 9).pitchUp(40));
        game(new Biobuzz());
        size(17, 17);
    }

    /** Waits for the launcher to be up to speed, then feeds everything the robot is holding into it. */
    public Command launch() {
        return Commands.sequence(
                Commands.waitUntil(launcher::ready).timeout(1.2),
                intake.in().timeout(() -> feedTime));
    }
}
