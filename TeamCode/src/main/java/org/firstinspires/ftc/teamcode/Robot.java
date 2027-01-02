package org.firstinspires.ftc.teamcode;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.PositionMotor;
import io.github.rejatkrishnan.lodestar.mechanism.Positions;
import io.github.rejatkrishnan.lodestar.mechanism.Roller;
import io.github.rejatkrishnan.lodestar.mechanism.Sensor;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;

/**
 * Your robot. This is the only file you have to edit before tuning.
 *
 * <p>Every name in quotes is one from the robot configuration on the Driver Station. Capital letters, spaces and signs may differ.
 */
public class Robot extends LodestarRobot {

    // STEP 4 (later): mechanisms. Take away the // in front of the ones you have, and change the names.
    // Then run "Lodestar 5: Tune Mechanisms" on the Driver Station. It measures the rest.
    // As soon as the intake and the launcher are here, driver control and the SMART programs drive to the HIVE and launch.
    // How fast the launcher has to turn, you find out in driver control: press up or down until the balls go in. See docs/teleport.md.
    //
    // public final Roller intake = add(new Roller("intake"));
    // public final Flywheel launcher = add(new Flywheel("launcher"));
    // public final PositionMotor lift = add(PositionMotor.lift("lift"));     // inches, 0 is the bottom
    // public final PositionMotor arm = add(PositionMotor.arm("arm"));        // degrees, 0 is level
    // public final PositionMotor turret = add(PositionMotor.turret("turret")); // degrees, 0 is ahead
    // public final Positions claw = add(new Positions("claw").at("open", 0.20).at("closed", 0.55));
    // public final Sensor beam = add(new Sensor("beam").countsBalls());      // each ball passes it, so the robot knows how many it has

    public Robot() {
        // STEP 1: the four drive motors. Auto Tune finds out which way each one turns, and which wheel it turns. Only if the robot has an
        // OTOS or no odometry wheels, they have to be in this order: front left, front right, back left, back right.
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

        // STEP 3 (optional): a camera on the front, tilted up by about 40 degrees. It sees where the robot is, and which opening of the HIVE
        // is up. Nobody has to measure where it sits: the robot finds that out while you drive around.
        // webcam("Webcam 1");
        // limelight("limelight");
        //
        // A second one that sees other robots, and balls on the floor. Here you have to measure: inches in front of the robot's center, left of
        // it, and above the floor.
        // webcam("Webcam 2", CameraMount.at(7, 3, 9).pitchUp(-10));

        game(new Biobuzz());
        size(18, 18); // length and width in inches, with everything that sticks out. The robot goes by it when it finds its own way
        // intakeWidth(12); // how many inches wide the opening is that balls go into, if it is at the front. The robot drives over balls with it
    }
}
