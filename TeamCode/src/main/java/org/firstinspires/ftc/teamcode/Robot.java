package org.firstinspires.ftc.teamcode;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.PositionMotor;
import io.github.rejatkrishnan.lodestar.mechanism.Positions;
import io.github.rejatkrishnan.lodestar.mechanism.Roller;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;

/**
 * Your robot. This is the only file you have to edit before tuning.
 *
 * <p>Every name in quotes must match a name in the robot configuration on the Driver Station.
 */
public class Robot extends LodestarRobot {

    // STEP 4 (later): mechanisms. Take away the // in front of the ones you have, and change the names.
    // Then run "Lodestar 5: Tune Mechanisms" on the Driver Station. It measures the rest.
    //
    // public final Roller intake = add(new Roller("intake"));
    // public final Flywheel launcher = add(new Flywheel("launcher")
    //         .shot(28, 2600)      // 28 inches from the HIVE, spin at 2600 RPM
    //         .shot(60, 3300));
    // public final PositionMotor lift = add(PositionMotor.lift("lift"));     // inches, 0 is the bottom
    // public final PositionMotor arm = add(PositionMotor.arm("arm"));        // degrees, 0 is level
    // public final PositionMotor turret = add(PositionMotor.turret("turret")); // degrees, 0 is ahead
    // public final Positions claw = add(new Positions("claw").at("open", 0.20).at("closed", 0.55));

    public Robot() {
        // STEP 1: the four drive motors. Their directions do not matter. Auto Tune finds them.
        motors("frontLeft", "frontRight", "backLeft", "backRight");

        // STEP 2: odometry. Keep ONE of these five lines. The last one is for robots without any odometry wheels.
        pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
        // otos("sensor_otos");  // a SparkFun OTOS, 10 mm above the tiles
        // twoWheels("forward", "strafe", OdometryPod.GOBILDA_4_BAR);
        // threeWheels("left", "right", "strafe", OdometryPod.GOBILDA_4_BAR);
        // driveEncoders();

        // Are the drive wheels not centered in the frame? Then say where the odometry wheels are, in inches from the
        // middle of the robot: how far LEFT the forward wheel is, then how far IN FRONT the strafe wheel is.
        // Right and behind are minus.
        // odometryWheelsAt(3.0, -6.5);

        // STEP 3 (optional): cameras. Inches in front of the robot's center, left of it, and above the floor.
        // webcam("Webcam 1", CameraMount.at(7, 0, 9).pitchUp(40));
        // limelight("limelight", CameraMount.at(7, 0, 9).pitchUp(40));

        game(new Biobuzz());
        size(18, 18); // length and width in inches. Measure to the outside, because squareUp() goes by it
    }
}
