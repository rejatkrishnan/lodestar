package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoController;
import com.qualcomm.robotcore.hardware.ServoControllerEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.RobotLog;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.WarmUp;
import io.github.rejatkrishnan.lodestar.control.BatteryModel;
import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.control.Drivetrain;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.AnalogEncoder;
import io.github.rejatkrishnan.lodestar.hardware.CrServoIO;
import io.github.rejatkrishnan.lodestar.hardware.DeviceSearch;
import io.github.rejatkrishnan.lodestar.hardware.EncoderIO;
import io.github.rejatkrishnan.lodestar.hardware.Hub;
import io.github.rejatkrishnan.lodestar.hardware.HubEncoder;
import io.github.rejatkrishnan.lodestar.hardware.HubMotor;
import io.github.rejatkrishnan.lodestar.hardware.HubServo;
import io.github.rejatkrishnan.lodestar.hardware.Level;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.hardware.OtosIO;
import io.github.rejatkrishnan.lodestar.hardware.PortEncoder;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.hardware.SensorIO;
import io.github.rejatkrishnan.lodestar.hardware.ServoIO;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.DriveWheelOdometry;
import io.github.rejatkrishnan.lodestar.localization.Odometry;
import io.github.rejatkrishnan.lodestar.localization.OtosOdometry;
import io.github.rejatkrishnan.lodestar.localization.TagCamera;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.localization.WheelOdometry;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

/**
 * Connects Lodestar to the REV hubs.
 *
 * <p>Each hub is read once per loop with a bulk read, which covers every encoder. Motors and servos are
 * only written when their value really changes. Those two things are what keep the loop fast.
 */
public final class FtcHardware extends FtcStorage implements RobotHardware {
    /** How far the wheels of the last OpMode's odometry have rolled since then. Their hub counts on while no OpMode runs. */
    private static Supplier<Pose> lastWheels;

    /** What read the OTOS in the last OpMode, or null. The sensor counts on, too. */
    private static OtosOdometry lastOtos;

    /**
     * After so many loops of practice, nothing gets any quicker. Android translates whatever has run 10,000 times, and each loop has four
     * motors. And how many there were since the app has started.
     */
    private static final int ENOUGH = 3000;
    private static int practised;

    private final HardwareMap map;
    private final Configuration configuration;
    private final List<FtcHub> hubs = new ArrayList<>();
    private final VoltageSensor battery;
    private IMU imu;
    private double volts = 12, readAt = -1;
    private double voltageInterval = BatteryModel.EVERY;
    private HubMotor[] wheels; // or null if nobody has asked for them

    public FtcHardware(HardwareMap map) {
        this.map = map;
        configuration = new Configuration(map);
        for (LynxModule each : map.getAll(LynxModule.class)) hubs.add(new FtcHub(each, map.getNamesOf(each), clock()));
        battery = map.voltageSensor.iterator().hasNext() ? map.voltageSensor.iterator().next() : null;
        voltage();
    }

    @Override
    public Clock clock() {
        return Clock.SYSTEM;
    }

    @Override
    public void beginLoop() {
        for (int i = 0; i < hubs.size(); i++) hubs.get(i).beginLoop();
    }

    /**
     * Tells the drive motors to stay off, over and over. Call this in each loop before START.
     *
     * <p>Android runs new code slowly until it has run thousands of times, see {@link WarmUp}. That is also true for the FTC SDK. Its part
     * in reading the hubs gets quick by itself between INIT and START, but without this nothing would tell the motors anything then.
     */
    void practise() {
        if (wheels == null || practised >= ENOUGH) return;
        practised++;
        for (HubMotor each : wheels) each.stayOff();
    }

    @Override
    public double voltage() {
        double now = Clock.SYSTEM.seconds();
        if (battery != null && now - readAt >= voltageInterval) {
            double v = battery.getVoltage();
            if (v > 5 && v < 20) volts = v;
            readAt = now;
        }
        return volts;
    }

    @Override
    public void readVoltageOften(boolean often) {
        voltageInterval = often ? 0 : BatteryModel.EVERY;
    }

    // ---- Motors and servos -----------------------------------------------------------------------------

    @Override
    public HubMotor motor(String name) {
        DcMotorEx motor = configuration.find(DcMotorEx.class, "motor", name);
        return new HubMotor(hubOf(motor.getController()), motor.getPortNumber(), new FtcMotor(motor));
    }

    /** What Lodestar knows about the hub that a motor or a servo is plugged into. */
    private Hub hubOf(HardwareDevice controller) {
        FtcHub hub = find(controller);
        hub.add(controller);
        return hub.hub;
    }

    private FtcHub find(HardwareDevice device) {
        for (FtcHub each : hubs) if (each.has(device)) return each;
        FtcHub unknown = new FtcHub(null, Collections.emptySet(), clock());
        hubs.add(unknown);
        return unknown;
    }

    @Override
    public List<Hub> hubs() {
        List<Hub> all = new ArrayList<>();
        for (FtcHub each : hubs) all.add(each.hub);
        return all;
    }

    @Override
    public ServoIO servo(String name) {
        Servo servo = configuration.find(Servo.class, "servo", name);
        return servo(servo.getController(), servo.getPortNumber(), servo::setPosition);
    }

    @Override
    public CrServoIO crServo(String name) {
        CRServo servo = configuration.find(CRServo.class, "continuous servo", name);
        return servo(servo.getController(), servo.getPortNumber(), servo::setPower);
    }

    @Override
    public EncoderIO encoder(String name) {
        HardwareDevice device = configuration.findAny(Configuration.ENCODERS, "encoder", name);
        if (device instanceof DcMotorEx) return new PortEncoder(hubOf(((DcMotorEx) device).getController()), ((DcMotorEx) device).getPortNumber());
        AnalogInput input = (AnalogInput) device;
        return new AnalogEncoder(find(input).hub, input::getVoltage, input.getMaxVoltage());
    }

    @Override
    public SensorIO sensor(String name) {
        HardwareDevice device = configuration.findAny(FtcSensor.KINDS, "sensor", name);
        return new FtcSensor(device, find(device).hub);
    }

    private HubServo servo(ServoController controller, int port, DoubleConsumer servo) {
        return new HubServo(hubOf(controller), new Hub.Output() {
            @Override
            public void tell(double value) {
                servo.accept(value);
            }

            @Override
            public boolean isOn() {
                return !(controller instanceof ServoControllerEx) || ((ServoControllerEx) controller).isServoPwmEnabled(port);
            }

            @Override
            public void letGo() {
                if (controller instanceof ServoControllerEx) ((ServoControllerEx) controller).setServoPwmDisable(port);
            }
        });
    }

    @Override
    public Drivetrain drivetrain(String[] names, boolean[] reversed) {
        // A robot with two drive motors names each of them twice, once for each wheel on that side.
        boolean two = names[0].equals(names[2]) && names[1].equals(names[3]);
        HubMotor[] each = DeviceSearch.all(two ? new String[] {names[0], names[1]} : names, this::motor).toArray(new HubMotor[0]);
        HubMotor[] motors = two ? new HubMotor[] {each[0], each[1], each[0], each[1]} : each;
        for (int i = 0; i < each.length; i++) {
            each[i].setReversed(reversed[i]);
            each[i].setBrake(true);
        }
        wheels = each;
        return new Drivetrain() {
            @Override
            public void setPowers(double frontLeft, double frontRight, double backLeft, double backRight) {
                motors[0].setPower(frontLeft);
                motors[1].setPower(frontRight);
                if (two) return;
                motors[2].setPower(backLeft);
                motors[3].setPower(backRight);
            }

            @Override
            public double amps(int motor) {
                return motors[motor].amps();
            }

            @Override
            public boolean listens(int motor) {
                return motors[motor].answers();
            }

            @Override
            public double lostPowerAt(int motor) {
                return motors[motor].lostAt();
            }

            @Override
            public double voltage() {
                return FtcHardware.this.voltage();
            }
        };
    }

    // ---- Odometry ----------------------------------------------------------------------------------------

    @Override
    public Odometry pinpoint(String name, OdometryPod pod, RobotCalibration calibration) {
        GoBildaPinpointDriver pinpoint = configuration.findSensor(GoBildaPinpointDriver.class, "goBILDA Pinpoint", name);
        return new PinpointOdometry(pinpoint, pod, calibration.pods, Clock.SYSTEM).at(find(pinpoint).hub);
    }

    @Override
    public Odometry otos(String name, RobotCalibration calibration) {
        SparkFunOTOS otos = configuration.findSensor(SparkFunOTOS.class, "SparkFun OTOS", name);
        OtosIO sensor = new FtcOtos(otos, Clock.SYSTEM);
        OtosIO.Reading reading = new OtosIO.Reading();
        if (lastOtos != null) RollsOut.until(() -> sensor.read(reading) ? new Pose(reading.x, reading.y, reading.heading) : null);
        lastOtos = new OtosOdometry(sensor, lastOtos, calibration.pods, Clock.SYSTEM).at(find(otos).hub);
        return lastOtos;
    }

    @Override
    public Odometry twoWheels(String forward, String strafe, OdometryPod pod, RobotCalibration calibration) {
        Pose moved = movedMeanwhile(); // before the gyro starts over
        List<HubEncoder> each = encoders(pod, forward, strafe);
        WheelOdometry wheels =
                WheelOdometry.twoWheels(each.get(0), each.get(1), gyroNeeded(), calibration.pods, Clock.SYSTEM).after(moved);
        lastWheels = wheels::movedSince;
        return wheels;
    }

    @Override
    public Odometry threeWheels(
            String left, String right, String strafe, OdometryPod pod, RobotCalibration calibration) {
        Pose moved = movedMeanwhile();
        List<HubEncoder> each = encoders(pod, left, right, strafe);
        WheelOdometry wheels = WheelOdometry.threeWheels(each.get(0), each.get(1), each.get(2),
                gyroNeeded(), calibration.pods, Clock.SYSTEM).after(moved);
        lastWheels = wheels::movedSince;
        return wheels;
    }

    @Override
    public Odometry driveEncoders(String[] motors, RobotCalibration calibration) {
        Pose moved = movedMeanwhile();
        DriveWheelOdometry wheels =
                new DriveWheelOdometry(driveTicks(motors, true), gyroNeeded(), calibration.pods, Clock.SYSTEM).after(moved);
        lastWheels = wheels::movedSince;
        return wheels;
    }

    @Override
    public DoubleSupplier[] driveTicks(String[] motors) {
        return driveTicks(motors, false);
    }

    private DoubleSupplier[] driveTicks(String[] motors, boolean areOdometry) {
        return DeviceSearch.all(motors, name -> encoder("motor", name, 1, areOdometry)).toArray(new DoubleSupplier[0]);
    }

    /** How far the robot has moved since the last OpMode, or null. */
    private static Pose movedMeanwhile() {
        try {
            return lastWheels == null ? null : RollsOut.until(lastWheels);
        } catch (RuntimeException e) {
            return null; // they are from a robot configuration that is not in use any more
        }
    }

    /** Inches rolled by odometry wheels. */
    private List<HubEncoder> encoders(OdometryPod pod, String... names) {
        return DeviceSearch.all(names, name -> encoder("motor port", name, pod.ticksPerInch, true));
    }

    /** What the hub counts at the port with this name. */
    private HubEncoder encoder(String kind, String name, double ticks, boolean isOdometry) {
        DcMotorEx motor = configuration.find(DcMotorEx.class, kind, name);
        Hub hub = hubOf(motor.getController());
        if (isOdometry) hub.hasOdometry();
        return new HubEncoder(hub, motor.getPortNumber(), ticks);
    }

    @Override
    public DoubleSupplier gyro() {
        IMU imu = imu();
        return imu == null ? null : new HubGyro(imu);
    }

    private DoubleSupplier gyroNeeded() {
        DoubleSupplier gyro = gyro();
        if (gyro == null) {
            throw new IllegalStateException("The robot configuration has no IMU. It is on the Control Hub's I2C bus 0.");
        }
        return gyro;
    }

    @Override
    public Level level() {
        IMU imu = imu();
        return imu == null ? null : new HubLevel(imu, Clock.SYSTEM);
    }

    /** The Control Hub's own IMU, or null. It is started only once, because its heading starts over with it. */
    private IMU imu() {
        if (imu == null) {
            List<IMU> all = map.getAll(IMU.class);
            if (all.isEmpty()) return null;
            imu = all.get(0);
            // The gyro and the level work however the hub is mounted, so any mounting will do here.
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                    RevHubOrientationOnRobot.LogoFacingDirection.UP,
                    RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
        }
        return imu;
    }

    // ---- Cameras -----------------------------------------------------------------------------------------

    @Override
    public TagCamera webcam(String name, CameraMount mount, TagMap tags) {
        return new WebcamTags(configuration.findSensor(WebcamName.class, "webcam", name), name, mount);
    }

    @Override
    public TagCamera limelight(String name, CameraMount mount, TagMap tags) {
        return new LimelightTags(configuration.findSensor(Limelight3A.class, "Limelight", name), name, mount);
    }

    // ---- The Driver Station ----------------------------------------------------------------------------------

    @Override
    public void warn(String message) {
        RobotLog.addGlobalWarningMessage("Lodestar: " + message);
    }

    @Override
    public void clearWarnings() {
        RobotLog.clearGlobalWarningMsg();
    }
}
