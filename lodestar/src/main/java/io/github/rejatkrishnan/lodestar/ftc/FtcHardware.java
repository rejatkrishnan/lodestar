package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorController;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.RobotLog;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.control.Drivetrain;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.CrServoIO;
import io.github.rejatkrishnan.lodestar.hardware.Level;
import io.github.rejatkrishnan.lodestar.hardware.MotorIO;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.hardware.ServoIO;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.Odometry;
import io.github.rejatkrishnan.lodestar.localization.TagCamera;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.localization.WheelOdometry;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.text.SimpleDateFormat;
import java.util.Arrays;
import java.util.Date;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Properties;
import java.util.function.DoubleSupplier;
import java.util.function.IntSupplier;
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

    /** What happened in the last few runs. */
    private static final File LOG_FOLDER = new File(AppUtil.FIRST_FOLDER, "lodestar/logs");
    private static final int LOGS_KEPT = 12;

    /** The odometry wheels of the last OpMode. Their hub counts on while no OpMode runs. */
    private static WheelOdometry lastWheels;

    private final HardwareMap map;
    private final List<LynxModule> hubs;
    private final Map<DcMotorController, HubRead> reads = new HashMap<>();
    private final VoltageSensor battery;
    private IMU imu;
    private double volts = 12, readAt = -1;
    private double voltageInterval = 0.06;

    public FtcHardware(HardwareMap map) {
        this.map = map;
        hubs = map.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        battery = map.voltageSensor.iterator().hasNext() ? map.voltageSensor.iterator().next() : null;
        voltage();
    }

    @Override
    public Clock clock() {
        return Clock.SYSTEM;
    }

    @Override
    public void beginLoop() {
        for (int i = 0; i < hubs.size(); i++) hubs.get(i).clearBulkCache();
        for (HubRead each : reads.values()) each.beginLoop();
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
        voltageInterval = often ? 0 : 0.06;
    }

    /** Finds a device, or explains what is wrong in words a team can act on. */
    private <T extends HardwareDevice> T find(Class<T> type, String kind, String name) {
        T device = map.tryGet(type, name);
        if (device == null) {
            throw new IllegalArgumentException("There is no " + kind + " called \"" + name
                    + "\" in the robot configuration. It has: " + map.getAllNames(type)
                    + ". Fix the name in Robot.java, or in Configure Robot on the Driver Station.");
        }
        return device;
    }

    // ---- Motors and servos -----------------------------------------------------------------------------

    @Override
    public MotorIO motor(String name) {
        DcMotorEx motor = find(DcMotorEx.class, "motor", name);
        return new FtcMotor(motor, readOf(motor));
    }

    private HubRead readOf(DcMotorEx motor) {
        return reads.computeIfAbsent(motor.getController(), c -> new HubRead(clock()));
    }

    @Override
    public ServoIO servo(String name) {
        Servo servo = find(Servo.class, "servo", name);
        return new ServoIO() {
            private double sent = Double.NaN;

            @Override
            public void setPosition(double position) {
                if (position == sent) return;
                servo.setPosition(position);
                sent = position;
            }
        };
    }

    @Override
    public CrServoIO crServo(String name) {
        CRServo servo = find(CRServo.class, "continuous servo", name);
        return new CrServoIO() {
            private double sent = Double.NaN;

            @Override
            public void setPower(double power) {
                if (power == sent) return;
                servo.setPower(power);
                sent = power;
            }
        };
    }

    @Override
    public Drivetrain drivetrain(String[] names, boolean[] reversed) {
        MotorIO[] motors = new MotorIO[4];
        for (int i = 0; i < 4; i++) {
            motors[i] = motor(names[i]);
            motors[i].setReversed(reversed[i]);
            motors[i].setBrake(true);
        }
        return new Drivetrain() {
            @Override
            public void setPowers(double frontLeft, double frontRight, double backLeft, double backRight) {
                motors[0].setPower(frontLeft);
                motors[1].setPower(frontRight);
                motors[2].setPower(backLeft);
                motors[3].setPower(backRight);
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
        return new PinpointOdometry(find(GoBildaPinpointDriver.class, "goBILDA Pinpoint", name), pod,
                calibration.pods, Clock.SYSTEM);
    }

    @Override
    public Odometry twoWheels(String forward, String strafe, OdometryPod pod, RobotCalibration calibration) {
        Pose moved = movedMeanwhile(); // before the gyro starts over
        lastWheels = WheelOdometry.twoWheels(
                encoder(forward, pod), encoder(strafe, pod), gyroNeeded(), calibration.pods, Clock.SYSTEM).after(moved);
        return lastWheels;
    }

    @Override
    public Odometry threeWheels(
            String left, String right, String strafe, OdometryPod pod, RobotCalibration calibration) {
        Pose moved = movedMeanwhile();
        lastWheels = WheelOdometry.threeWheels(encoder(left, pod), encoder(right, pod), encoder(strafe, pod),
                gyroNeeded(), calibration.pods, Clock.SYSTEM).after(moved);
        return lastWheels;
    }

    /** How far the robot has moved since the last OpMode, or null. */
    private static Pose movedMeanwhile() {
        try {
            return lastWheels == null ? null : lastWheels.movedSince();
        } catch (RuntimeException e) {
            return null; // they are from a robot configuration that is not in use any more
        }
    }

    /** Inches rolled. Read through the port, so a drive motor on the same port cannot flip its sign. */
    private DoubleSupplier encoder(String name, OdometryPod pod) {
        DcMotorEx motor = find(DcMotorEx.class, "motor port", name);
        int port = motor.getPortNumber();
        IntSupplier position = () -> motor.getController().getMotorCurrentPosition(port);
        HubRead hub = readOf(motor);
        return () -> hub.read(position) / pod.ticksPerInch;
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

    /** Writes it in the background, because the Driver Station does not wait long for a program to end. */
    @Override
    public void saveLog(String kind, Supplier<String> table) {
        String name = new SimpleDateFormat("yyyy-MM-dd-HH-mm-ss", Locale.US).format(new Date()) + "-" + kind + ".csv";
        Thread writer = new Thread(() -> {
            try {
                LOG_FOLDER.mkdirs();
                String[] old = LOG_FOLDER.list();
                if (old != null) {
                    Arrays.sort(old);
                    for (int i = 0; i <= old.length - LOGS_KEPT; i++) new File(LOG_FOLDER, old[i]).delete();
                }
                try (OutputStream out = new FileOutputStream(new File(LOG_FOLDER, name))) {
                    out.write(table.get().getBytes("UTF-8"));
                }
            } catch (IOException | RuntimeException e) {
                RobotLog.ee("Lodestar", e, "could not save the log");
            }
        }, "Lodestar log");
        writer.setPriority(Thread.MIN_PRIORITY);
        writer.start();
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
