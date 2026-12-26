package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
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
import io.github.rejatkrishnan.lodestar.hardware.CodeFiles;
import io.github.rejatkrishnan.lodestar.hardware.CrServoIO;
import io.github.rejatkrishnan.lodestar.hardware.DeviceSearch;
import io.github.rejatkrishnan.lodestar.hardware.Hub;
import io.github.rejatkrishnan.lodestar.hardware.HubEncoder;
import io.github.rejatkrishnan.lodestar.hardware.HubMotor;
import io.github.rejatkrishnan.lodestar.hardware.HubServo;
import io.github.rejatkrishnan.lodestar.hardware.Level;
import io.github.rejatkrishnan.lodestar.hardware.Logs;
import io.github.rejatkrishnan.lodestar.hardware.MissingDevices;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.hardware.OtosIO;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.hardware.ServoIO;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.DriveWheelOdometry;
import io.github.rejatkrishnan.lodestar.localization.Odometry;
import io.github.rejatkrishnan.lodestar.localization.OtosOdometry;
import io.github.rejatkrishnan.lodestar.localization.TagCamera;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.localization.WheelOdometry;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.Properties;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

/**
 * Connects Lodestar to the REV hubs.
 *
 * <p>Each hub is read once per loop with a bulk read, which covers every encoder. Motors and servos are
 * only written when their value really changes. Those two things are what keep the loop fast.
 */
public final class FtcHardware implements RobotHardware {
    /** Where the tuning OpModes save what they measure. */
    public static final File CALIBRATION_FILE =
            new File(AppUtil.FIRST_FOLDER, "lodestar/calibration.properties");

    /** Where numbers changed on the dashboard are kept. */
    private static final File VALUES_FILE = new File(AppUtil.FIRST_FOLDER, "lodestar/values.properties");

    /** What a team has written and uploaded with OnBot Java. */
    private static final CodeFiles CODE = new BlocksPaths(new OnBotJava(AppUtil.FIRST_FOLDER));
    private static final File UPLOADS = new File(AppUtil.FIRST_FOLDER, "ExternalLibraries");

    private static final Logs LOGS = new FtcLogs();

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
    private final List<FtcHub> hubs = new ArrayList<>();
    private final VoltageSensor battery;
    private IMU imu;
    private double volts = 12, readAt = -1;
    private double voltageInterval = BatteryModel.EVERY;
    private HubMotor[] wheels; // or null if nobody has asked for them

    public FtcHardware(HardwareMap map) {
        this.map = map;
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

    /** Finds a device, or explains what is wrong in words a team can act on. */
    private <T extends HardwareDevice> T find(Class<T> type, String kind, String name) {
        T device = map.tryGet(type, name);
        if (device == null) throw new MissingDevices(kind, name, map.getAllNames(type), typeOf(name));
        return device;
    }

    /** What the robot configuration has under a name, such as "Servo", or null. */
    private String typeOf(String name) {
        for (HardwareDevice each : map.unsafeIterable()) { // unlike all other ways, this one doesn't start each sensor
            if (map.getNamesOf(each).contains(name.trim())) return each.getDeviceName();
        }
        return null;
    }

    // ---- Motors and servos -----------------------------------------------------------------------------

    @Override
    public HubMotor motor(String name) {
        DcMotorEx motor = find(DcMotorEx.class, "motor", name);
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
        Servo servo = find(Servo.class, "servo", name);
        return servo(servo.getController(), servo.getPortNumber(), servo::setPosition);
    }

    @Override
    public CrServoIO crServo(String name) {
        CRServo servo = find(CRServo.class, "continuous servo", name);
        return servo(servo.getController(), servo.getPortNumber(), servo::setPower);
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
        });
    }

    @Override
    public Drivetrain drivetrain(String[] names, boolean[] reversed) {
        HubMotor[] motors = DeviceSearch.all(names, this::motor).toArray(new HubMotor[0]);
        for (int i = 0; i < 4; i++) {
            motors[i].setReversed(reversed[i]);
            motors[i].setBrake(true);
        }
        wheels = motors;
        return new Drivetrain() {
            @Override
            public void setPowers(double frontLeft, double frontRight, double backLeft, double backRight) {
                motors[0].setPower(frontLeft);
                motors[1].setPower(frontRight);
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
        GoBildaPinpointDriver pinpoint = find(GoBildaPinpointDriver.class, "goBILDA Pinpoint", name);
        return new PinpointOdometry(pinpoint, pod, calibration.pods, Clock.SYSTEM).at(find(pinpoint).hub);
    }

    @Override
    public Odometry otos(String name, RobotCalibration calibration) {
        SparkFunOTOS otos = find(SparkFunOTOS.class, "SparkFun OTOS", name);
        OtosIO sensor = new FtcOtos(otos, Clock.SYSTEM);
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
            return lastWheels == null ? null : lastWheels.get();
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
        DcMotorEx motor = find(DcMotorEx.class, kind, name);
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
        return new WebcamTags(find(WebcamName.class, "webcam", name), name, mount);
    }

    @Override
    public TagCamera limelight(String name, CameraMount mount, TagMap tags) {
        return new LimelightTags(find(Limelight3A.class, "Limelight", name), name, mount);
    }

    // ---- Calibration ---------------------------------------------------------------------------------------

    @Override
    public RobotCalibration loadCalibration() {
        if (!CALIBRATION_FILE.exists()) return null;
        try {
            return RobotCalibration.load(CALIBRATION_FILE);
        } catch (IOException e) {
            RobotLog.addGlobalWarningMessage("Lodestar: " + e.getMessage());
            return null;
        }
    }

    @Override
    public Properties loadValues() {
        if (!VALUES_FILE.exists()) return null;
        Properties p = new Properties();
        try (InputStream in = new FileInputStream(VALUES_FILE)) {
            p.load(in);
        } catch (IOException | IllegalArgumentException e) {
            RobotLog.addGlobalWarningMessage("Lodestar: could not read the saved dashboard values, so the code's are used.");
            return null;
        }
        return p;
    }

    @Override
    public void saveValues(Properties values) {
        VALUES_FILE.getParentFile().mkdirs();
        try (OutputStream out = new FileOutputStream(VALUES_FILE)) {
            values.store(out, "Numbers changed on the Lodestar dashboard. Delete this file to use the code's.");
        } catch (IOException e) {
            RobotLog.addGlobalWarningMessage("Lodestar: could not save the dashboard values: " + e.getMessage());
        }
    }

    @Override
    public void warn(String message) {
        RobotLog.addGlobalWarningMessage("Lodestar: " + message);
    }

    @Override
    public void clearWarnings() {
        RobotLog.clearGlobalWarningMsg();
    }

    @Override
    public Logs logs() {
        return LOGS;
    }

    @Override
    public CodeFiles code() {
        return CODE;
    }

    @Override
    public File uploads() {
        return UPLOADS;
    }

    @Override
    public void saveCalibration(RobotCalibration calibration) {
        try {
            calibration.save(CALIBRATION_FILE);
        } catch (IOException e) {
            throw new IllegalStateException("Could not save the calibration: " + e.getMessage(), e);
        }
    }
}
