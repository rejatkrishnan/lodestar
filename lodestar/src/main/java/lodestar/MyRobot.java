package lodestar;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.GoBildaOdometryPods;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import io.github.rejatkrishnan.lodestar.ftc.BlocksProgram;
import org.firstinspires.ftc.robotcore.external.ExportClassToBlocks;
import org.firstinspires.ftc.robotcore.external.ExportToBlocks;

/**
 * Blocks that say what a robot is made of, for teams that program with FTC Blocks. One program, such as "Robot Setup", has them all and ends with
 * {@link #save}. After that, every other program and the tuning programs know the robot.
 *
 * <p>In Java, write a class {@code Robot extends LodestarRobot} instead.
 */
@ExportClassToBlocks
public final class MyRobot {
    private static final int HUE = 210;

    private MyRobot() {}

    // Whoever changes this file: programs that teams have saved find a block by the name of its method and by the types of its parameters.
    // So neither may ever change. New blocks are welcome.

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "The four motors that turn the mecanum wheels. Write their names as they are in the robot configuration.",
            parameterLabels = {"", "front left", "front right", "back left", "back right"},
            parameterDefaultValues = {"", "frontLeft", "frontRight", "backLeft", "backRight"})
    public static void motors(LinearOpMode opMode, String frontLeft, String frontRight, String backLeft, String backRight) {
        BlocksProgram.of(opMode).says("motors", frontLeft, frontRight, backLeft, backRight);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "For a robot with plain wheels instead of mecanum wheels: the motor on its left side and the one on its right side. If it has"
                    + " two on each side, write both names with a comma in between, the front one first.",
            parameterLabels = {"", "left side", "right side"},
            parameterDefaultValues = {"", "left_drive", "right_drive"})
    public static void tank(LinearOpMode opMode, String left, String right) {
        BlocksProgram.of(opMode).says("tank", left, right);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Only if a robot with plain wheels has omni wheels at one end: where the axle of its rubber wheels is. If it is behind the middle"
                    + " of the robot, the number is less than 0.",
            parameterLabels = {"", "inches in front of the middle"},
            parameterDefaultValues = {"", "-5.5"})
    public static void axleAt(LinearOpMode opMode, double inFront) {
        BlocksProgram.of(opMode).says("axleAt", inFront);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "The robot has a goBILDA Pinpoint with two odometry wheels.",
            parameterLabels = {"", "name", "odometry wheels"},
            parameterDefaultValues = {"", "pinpoint", "goBILDA_4_BAR_POD"})
    public static void pinpoint(LinearOpMode opMode, String name, GoBildaOdometryPods wheels) {
        BlocksProgram.of(opMode).says("pinpoint", name, wheels.name());
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "The robot has a SparkFun OTOS that looks at the floor from 10 mm above the tiles.",
            parameterLabels = {"", "name"},
            parameterDefaultValues = {"", "sensor_otos"})
    public static void otos(LinearOpMode opMode, String name) {
        BlocksProgram.of(opMode).says("otos", name);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "The robot has two odometry wheels, each plugged into the encoder port of a motor. Write the names of these two motors.",
            parameterLabels = {"", "wheel that rolls when it drives forward", "wheel that rolls when it drives sideways", "odometry wheels"},
            parameterDefaultValues = {"", "frontLeft", "frontRight", "goBILDA_4_BAR_POD"})
    public static void twoWheels(LinearOpMode opMode, String forward, String sideways, GoBildaOdometryPods wheels) {
        BlocksProgram.of(opMode).says("twoWheels", forward, sideways, wheels.name());
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "The robot has three odometry wheels, each plugged into the encoder port of a motor. Write the names of these three motors.",
            parameterLabels = {"", "left wheel", "right wheel", "wheel that rolls when it drives sideways", "odometry wheels"},
            parameterDefaultValues = {"", "frontLeft", "frontRight", "backLeft", "goBILDA_4_BAR_POD"})
    public static void threeWheels(LinearOpMode opMode, String left, String right, String sideways, GoBildaOdometryPods wheels) {
        BlocksProgram.of(opMode).says("threeWheels", left, right, sideways, wheels.name());
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "The robot has no odometry wheels. It goes by the encoders of its drive motors.",
            parameterLabels = {""}, parameterDefaultValues = {""})
    public static void driveEncoders(LinearOpMode opMode) {
        BlocksProgram.of(opMode).says("driveEncoders");
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Only if the odometry wheels are not from goBILDA: how large they are, and how far their encoder counts in one turn.",
            parameterLabels = {"", "diameter in inches", "encoder ticks in one turn"},
            parameterDefaultValues = {"", "1.378", "8192"})
    public static void otherWheels(LinearOpMode opMode, double diameter, double ticksPerTurn) {
        BlocksProgram.of(opMode).says("otherWheels", diameter, ticksPerTurn);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Only if the odometry wheels count a little too much or too little: push the robot exactly 48 inches forward in Test Drive,"
                    + " and write down how far y went up.",
            parameterLabels = {"", "inches that it was pushed", "inches that it counted"},
            parameterDefaultValues = {"", "48", "48"})
    public static void correctDistance(LinearOpMode opMode, double pushed, double counted) {
        BlocksProgram.of(opMode).says("correctDistance", pushed, counted);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Only if the drive wheels are not in the middle of the robot, or one end is much heavier: where the odometry is, measured"
                    + " from the middle. Give the place of the forward wheel to the left, and that of the sideways wheel to the front.",
            parameterLabels = {"", "inches left of the middle", "inches in front of the middle"},
            parameterDefaultValues = {"", "0", "0"})
    public static void odometryAt(LinearOpMode opMode, double left, double inFront) {
        BlocksProgram.of(opMode).says("odometryAt", left, inFront);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "How large the robot is, with everything that sticks out.",
            parameterLabels = {"", "length in inches", "width in inches"},
            parameterDefaultValues = {"", "18", "18"})
    public static void size(LinearOpMode opMode, double length, double width) {
        BlocksProgram.of(opMode).says("size", length, width);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "A webcam that looks for AprilTags. Measure where its lens is, from the middle of the robot and from the floor.",
            parameterLabels = {"", "name", "inches in front of the middle", "inches left of the middle", "inches above the floor",
                "degrees turned to the left", "degrees tilted up"},
            parameterDefaultValues = {"", "Webcam 1", "7", "0", "9", "0", "20"})
    public static void webcam(LinearOpMode opMode, String name, double inFront, double left, double up, double turnedLeft, double tiltedUp) {
        BlocksProgram.of(opMode).says("webcam", name, inFront, left, up, turnedLeft, tiltedUp);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "A Limelight 3A that looks for AprilTags. Measure where its lens is, from the middle of the robot and from the floor.",
            parameterLabels = {"", "name", "inches in front of the middle", "inches left of the middle", "inches above the floor",
                "degrees turned to the left", "degrees tilted up"},
            parameterDefaultValues = {"", "limelight", "7", "0", "9", "0", "20"})
    public static void limelight(LinearOpMode opMode, String name, double inFront, double left, double up, double turnedLeft, double tiltedUp) {
        BlocksProgram.of(opMode).says("limelight", name, inFront, left, up, turnedLeft, tiltedUp);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "A flywheel that launches. If several motors turn it, write all of their names with commas in between."
                    + " 28 ticks is right for a goBILDA motor without a gearbox.",
            parameterLabels = {"", "motor", "encoder ticks in one turn of the wheel"},
            parameterDefaultValues = {"", "launcher", "28"})
    public static void launcher(LinearOpMode opMode, String motor, double ticksPerTurn) {
        BlocksProgram.of(opMode).says("launcher", motor, ticksPerTurn);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "A lift or a slide, measured in inches from its lowest place. If several motors move it, write all of their names with"
                    + " commas in between.",
            parameterLabels = {"", "motor"}, parameterDefaultValues = {"", "lift"})
    public static void lift(LinearOpMode opMode, String motor) {
        BlocksProgram.of(opMode).says("lift", motor);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "An arm, measured in degrees: 0 is level and 90 is straight up. If several motors move it, write all of their names with"
                    + " commas in between.",
            parameterLabels = {"", "motor"}, parameterDefaultValues = {"", "arm"})
    public static void arm(LinearOpMode opMode, String motor) {
        BlocksProgram.of(opMode).says("arm", motor);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "A turret, measured in degrees: 0 is straight ahead and 90 is to the left.",
            parameterLabels = {"", "motor"}, parameterDefaultValues = {"", "turret"})
    public static void turret(LinearOpMode opMode, String motor) {
        BlocksProgram.of(opMode).says("turret", motor);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Only if servos move a lift, an arm or a turret, and not motors: which one. Continuous servos also need the block encoder.",
            parameterLabels = {"", "lift, arm or turret"}, parameterDefaultValues = {"", "arm"})
    public static void servos(LinearOpMode opMode, String mechanism) {
        BlocksProgram.of(opMode).says("servos", mechanism);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Only if a lift, an arm or a turret has an encoder that does not belong to its motor. Plug it into a motor port that is free,"
                    + " and call it a motor in the robot configuration. Or plug it into an analog port.",
            parameterLabels = {"", "lift, arm or turret", "encoder"}, parameterDefaultValues = {"", "arm", "armEncoder"})
    public static void encoder(LinearOpMode opMode, String mechanism, String encoder) {
        BlocksProgram.of(opMode).says("encoder", mechanism, encoder);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Only if the robot tips or lifts its wheels: how hard it may speed up and brake at most. 100 is gentle.",
            parameterLabels = {"", "inches per second, each second"}, parameterDefaultValues = {"", "160"})
    public static void maxAcceleration(LinearOpMode opMode, double most) {
        BlocksProgram.of(opMode).says("maxAcceleration", most);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Only if the robot shakes: how firmly it corrects itself. 1 is normal, and less is gentler.",
            parameterLabels = {"", "from 0.3 to 1.5"}, parameterDefaultValues = {"", "0.7"})
    public static void responsiveness(LinearOpMode opMode, double howFirm) {
        BlocksProgram.of(opMode).says("responsiveness", howFirm);
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Only if the robot stops and pushes back and forth although all of its cables are right: it never does that again.",
            parameterLabels = {""}, parameterDefaultValues = {""})
    public static void noCableCheck(LinearOpMode opMode) {
        BlocksProgram.of(opMode).says("noCableCheck");
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "For a competition: switches off the web pages of Lodestar. Take it out again to draw paths, to change numbers from a laptop,"
                    + " or to see what a run did.",
            parameterLabels = {""}, parameterDefaultValues = {""})
    public static void noDashboard(LinearOpMode opMode) {
        BlocksProgram.of(opMode).says("noDashboard");
    }

    @ExportToBlocks(heading = "call", color = HUE,
            tooltip = "Put this last. It looks whether the robot has everything that you have named, and saves it for all other programs."
                    + " Press INIT once, and the Driver Station says what comes next.",
            parameterLabels = {""}, parameterDefaultValues = {""})
    public static void save(LinearOpMode opMode) {
        BlocksProgram.of(opMode).save();
    }
}
