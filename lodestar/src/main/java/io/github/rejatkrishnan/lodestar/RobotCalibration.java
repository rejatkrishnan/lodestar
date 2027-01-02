package io.github.rejatkrishnan.lodestar;

import io.github.rejatkrishnan.lodestar.control.DriveModel;
import io.github.rejatkrishnan.lodestar.hardware.SafeFile;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.DriveWheels;
import io.github.rejatkrishnan.lodestar.localization.PodCalibration;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;
import java.util.Properties;
import java.util.TreeSet;

/**
 * Everything the tuning OpModes measured about one robot. It is saved in a small text file on the
 * Control Hub and loaded each time you press INIT, so there are no numbers to copy.
 */
public final class RobotCalibration {
    /** True for each drive motor that must be reversed: front left, front right, back left, back right. */
    public final boolean[] motorReversed;

    /**
     * True for each drive motor whose current the hub can't measure, in the same order. That hardly ever happens. But then a current of
     * 0 does not show that the motor is dead.
     */
    public final boolean[] currentUnknown;

    public final PodCalibration pods;
    public final DriveModel model;

    /**
     * Camera mounts by camera name, for the cameras that have been calibrated. On the robot they are saved as
     * seen from the point it turns around, like the odometry wheels.
     */
    public final Map<String, CameraMount> cameras;

    /** What Robot.java said about each of them at that time. */
    final Map<String, CameraMount> camerasInCode;

    /** What "Tune Mechanisms" measured, by mechanism name. */
    public final Map<String, Map<String, Double>> mechanisms;

    /** False until Auto Tune has finished. */
    public final boolean tuned;

    /** How far the robot really turns for each degree its sensors count. Test Drive measures it. */
    public final double headingScale;

    /**
     * How hard the robot can be pushed with all its wheels on the floor, in in/s^2. It is only measured on a robot
     * that lifts them before its tires slip, and is infinite for any other.
     */
    public final double hardestPush;

    /** The odometry the robot had when Auto Tune ran, such as "Pinpoint", or null if that was not saved. */
    public final String odometry;

    /** True when an earlier version of Auto Tune, which measured less exactly, wrote these numbers. */
    public final boolean outdated;

    /**
     * The names of the drive motors in the order that Robot.java said when Auto Tune ran, and then by the wheels that they turn: front left,
     * front right, back left, back right. Null if that is the same order.
     */
    private final String[][] motors;

    public RobotCalibration(
            boolean[] motorReversed, PodCalibration pods, DriveModel model,
            Map<String, CameraMount> cameras, Map<String, Map<String, Double>> mechanisms, boolean tuned) {
        this(motorReversed, new boolean[4], pods, model, cameras, new LinkedHashMap<>(), mechanisms, tuned, 1, Double.POSITIVE_INFINITY,
                null, false, null);
    }

    private RobotCalibration(
            boolean[] motorReversed, boolean[] currentUnknown, PodCalibration pods, DriveModel model, Map<String, CameraMount> cameras,
            Map<String, CameraMount> camerasInCode, Map<String, Map<String, Double>> mechanisms, boolean tuned,
            double headingScale, double hardestPush, String odometry, boolean outdated, String[][] motors) {
        this.motorReversed = motorReversed.clone();
        this.currentUnknown = currentUnknown.clone();
        this.pods = pods;
        this.model = model;
        this.cameras = new LinkedHashMap<>(cameras);
        this.camerasInCode = new LinkedHashMap<>(camerasInCode);
        this.mechanisms = new LinkedHashMap<>(mechanisms);
        this.tuned = tuned;
        this.headingScale = headingScale;
        this.hardestPush = hardestPush;
        this.odometry = odometry;
        this.outdated = outdated;
        this.motors = motors;
    }

    /** What a robot uses before it has been tuned: left motors reversed, and typical numbers. */
    public static RobotCalibration untuned() {
        return new RobotCalibration(new boolean[] {true, false, true, false}, PodCalibration.none(),
                DriveModel.untuned(), new LinkedHashMap<>(), new LinkedHashMap<>(), false);
    }

    /** What Auto Tune finds for a typical robot, whatever odometry it has. A simulated robot drives by this if nobody knows any better. */
    public static RobotCalibration usual() {
        return parse("version=2; tuned=true;"
                + "drive.kS.forward=0.98; drive.kS.strafe=1.75; drive.kS.turn=1.3; drive.kV.forward=0.1737; drive.kV.strafe=0.1745;"
                + "drive.kV.turn=2.337; drive.kA.forward=0.0331; drive.kA.strafe=0.0344; drive.kA.turn=0.2; drive.latency=0.016;"
                + "drive.batterySag=0.0326; drive.holds=1.24; drive.maxAccel.forward=194; drive.maxAccel.strafe=176; drive.maxAccel.turn=29.8;"
                + "drive.maxBrake.forward=251; drive.maxBrake.strafe=249; drive.weight.forward=0.025; drive.weight.left=-0.008;"
                + "drive.weight.twist=0.001; encoder.inches.forward=0.024; encoder.inches.strafe=0.02377; encoder.ticks.turn=558.9;"
                + "encoder.frontLeft.reversed=true; encoder.frontRight.reversed=false; encoder.backLeft.reversed=true;"
                + "encoder.backRight.reversed=false; motor.frontLeft.reversed=true; motor.frontRight.reversed=false;"
                + "motor.backLeft.reversed=true; motor.backRight.reversed=false; pod.forward.left=3.239; pod.forward.reversed=false;"
                + "pod.strafe.forward=-4.218; pod.strafe.reversed=false; pod.forwardRight.left=-5.6; pod.forwardRight.reversed=false");
    }

    /** The same for one with plain wheels: two of rubber at its back, and two omni wheels in front. */
    public static RobotCalibration usual(boolean plain) {
        if (!plain) return usual();
        return parse("version=2; tuned=true; drive.wheels=plain;"
                + "drive.kS.forward=1.05; drive.kS.strafe=1.05; drive.kS.turn=1.27; drive.kV.forward=0.1702; drive.kV.strafe=0.1702;"
                + "drive.kV.turn=1.209; drive.kA.forward=0.0343; drive.kA.strafe=0.0343; drive.kA.turn=0.4473; drive.latency=0.014;"
                + "drive.batterySag=0.0361; drive.maxAccel.forward=332; drive.maxAccel.strafe=140; drive.maxAccel.turn=17.1;"
                + "drive.maxBrake.forward=332; drive.maxBrake.strafe=140; drive.weight.forward=1.283;"
                + "encoder.inches.forward=0.02393; encoder.inches.strafe=0; encoder.ticks.turn=290.4;"
                + "encoder.frontLeft.reversed=true; encoder.frontRight.reversed=false; encoder.backLeft.reversed=true;"
                + "encoder.backRight.reversed=false; motor.frontLeft.reversed=true; motor.frontRight.reversed=false;"
                + "motor.backLeft.reversed=true; motor.backRight.reversed=false; pod.forward.left=3.218; pod.forward.reversed=false;"
                + "pod.strafe.forward=-4.284; pod.strafe.reversed=false; pod.forwardRight.left=-5.594; pod.forwardRight.reversed=false");
    }

    /** A robot with the same mechanisms and cameras, but with other wheels. So nobody knows yet how it drives. */
    RobotCalibration withOtherWheels(boolean plain) {
        RobotCalibration fresh = untuned();
        DriveModel model = plain ? fresh.model.withPlainWheels() : fresh.model;
        return new RobotCalibration(fresh.motorReversed, fresh.pods, model, cameras, mechanisms, false).withPartsOf(this);
    }

    /** Whether the robot has measured how hard its wheels can push before they slip. The encoders of the drive motors can't see that. */
    public boolean knowsGrip() {
        return !LodestarRobot.DRIVE_ENCODERS.equals(odometry);
    }

    /** This robot with the mechanisms and the cameras of another one. */
    public RobotCalibration withPartsOf(RobotCalibration other) {
        return new RobotCalibration(motorReversed, currentUnknown, pods, model, other.cameras, other.camerasInCode, other.mechanisms, tuned,
                headingScale, hardestPush, odometry, outdated, motors);
    }

    /**
     * The same robot, with its position at another point than the one it turns around, such as the middle of
     * its frame.
     *
     * @param forward how far in front of that point the robot turns around, in inches
     * @param left how far left of that point it turns around
     */
    RobotCalibration turningAround(double forward, double left) {
        Map<String, CameraMount> all = new LinkedHashMap<>();
        for (Map.Entry<String, CameraMount> e : cameras.entrySet()) {
            all.put(e.getKey(), e.getValue().movedBy(forward, left));
        }
        return new RobotCalibration(motorReversed, currentUnknown, pods.movedBy(forward, left), model.withPivot(forward, left), all,
                camerasInCode, mechanisms, tuned, headingScale, hardestPush, odometry, outdated, motors);
    }

    public RobotCalibration withDrive(boolean[] reversed, PodCalibration newPods, DriveModel newModel) {
        return new RobotCalibration(reversed, new boolean[4], newPods, newModel, cameras, camerasInCode, mechanisms, true, headingScale,
                Double.POSITIVE_INFINITY, odometry, false, motors);
    }

    /**
     * @param inCode the names of the drive motors as Robot.java says them
     * @param atWheels the same names, but each at the wheel that this motor turns
     */
    public RobotCalibration withMotors(String[] inCode, String[] atWheels) {
        String[][] known = Arrays.equals(inCode, atWheels) ? null : new String[][] {inCode.clone(), atWheels.clone()};
        return new RobotCalibration(motorReversed, currentUnknown, pods, model, cameras, camerasInCode, mechanisms, tuned, headingScale,
                hardestPush, odometry, outdated, known);
    }

    /**
     * The motor at each wheel, for a robot whose code says these names. If they are others than the ones it was tuned with, somebody has
     * corrected them.
     */
    String[] motorsOf(String[] inCode) {
        return motors != null && Arrays.equals(motors[0], inCode) ? motors[1].clone() : inCode;
    }

    /** @param which the drive motors whose current the hub can't measure */
    public RobotCalibration withCurrentUnknown(boolean[] which) {
        return new RobotCalibration(motorReversed, which, pods, model, cameras, camerasInCode, mechanisms, tuned, headingScale,
                hardestPush, odometry, outdated, motors);
    }

    /** @param push how hard the robot can be pushed before it lifts its wheels, in in/s^2 */
    public RobotCalibration withHardestPush(double push) {
        return new RobotCalibration(motorReversed, currentUnknown, pods, model, cameras, camerasInCode, mechanisms, tuned, headingScale,
                push, odometry, outdated, motors);
    }

    /** @param kind what the robot measures its position with, such as "Pinpoint" */
    public RobotCalibration withOdometry(String kind) {
        return new RobotCalibration(motorReversed, currentUnknown, pods, model, cameras, camerasInCode, mechanisms, tuned, headingScale,
                hardestPush, kind.replace(';', ',').replace('=', ' ').trim(), outdated, motors);
    }

    /**
     * @param mount where the camera was found to be
     * @param inCode what Robot.java says about it. When that changes, somebody has moved the camera.
     */
    public RobotCalibration withCamera(String name, CameraMount mount, CameraMount inCode) {
        Map<String, CameraMount> all = new LinkedHashMap<>(cameras), said = new LinkedHashMap<>(camerasInCode);
        all.put(name, mount);
        said.put(name, inCode);
        return new RobotCalibration(motorReversed, currentUnknown, pods, model, all, said, mechanisms, tuned, headingScale, hardestPush,
                odometry, outdated, motors);
    }

    /** @param numbers what the mechanism's tuning returned, or null to forget it */
    public RobotCalibration withMechanism(String name, Map<String, Double> numbers) {
        Map<String, Map<String, Double>> all = new LinkedHashMap<>(mechanisms);
        if (numbers == null) all.remove(name);
        else all.put(name, new LinkedHashMap<>(numbers));
        return new RobotCalibration(motorReversed, currentUnknown, pods, model, cameras, camerasInCode, all, tuned, headingScale,
                hardestPush, odometry, outdated, motors);
    }

    /** @param scale how far the robot really turns for each degree its sensors count */
    public RobotCalibration withHeadingScale(double scale) {
        return new RobotCalibration(motorReversed, currentUnknown, pods, model, cameras, camerasInCode, mechanisms, tuned, scale,
                hardestPush, odometry, outdated, motors);
    }

    // ---- Saving --------------------------------------------------------------------------------

    private static final String[] WHEELS = {"frontLeft", "frontRight", "backLeft", "backRight"};

    /** What it says for a robot with plain wheels. One with mecanum wheels has no such line. */
    private static final String WHEEL_KIND = "drive.wheels", PLAIN = "plain";

    /** The ends of the lines for a drive motor's names, see {@link #motors}. */
    private static final String IN_CODE = ".code.name", AT_WHEEL = ".name";

    /** How the robot's weight stands on its wheels, see {@link DriveModel#twist}. A robot tuned before 0.6.0 has none of these. */
    private static final String[] WEIGHT = {"drive.weight.twist", "drive.weight.forward", "drive.weight.left"};

    /**
     * Before 0.6.0, the reaction time also had in it how long a hub takes to read its battery and to tell the motors. On the first real
     * robot that made up the second number. Reaction times shorter than the first one come from a simulator. In seconds.
     */
    private static final double ON_A_HUB = 0.025, HUB_TAKES = 0.010;

    public Properties toProperties() {
        Properties p = new Properties();
        p.setProperty("version", outdated ? "1" : "2");
        if (odometry != null) p.setProperty("odometry", odometry);
        p.setProperty("tuned", Boolean.toString(tuned));
        for (int i = 0; i < 4; i++) {
            p.setProperty("motor." + WHEELS[i] + ".reversed", Boolean.toString(motorReversed[i]));
            if (currentUnknown[i]) p.setProperty("motor." + WHEELS[i] + ".currentUnknown", "true");
            if (motors != null) {
                p.setProperty("motor." + WHEELS[i] + IN_CODE, motors[0][i]);
                p.setProperty("motor." + WHEELS[i] + AT_WHEEL, motors[1][i]);
            }
        }
        put(p, "pod.forward.left", pods.forwardLeft);
        put(p, "pod.forwardRight.left", pods.forwardRightLeft);
        put(p, "pod.strafe.forward", pods.strafeForward);
        p.setProperty("pod.forward.reversed", Boolean.toString(pods.forwardReversed));
        p.setProperty("pod.forwardRight.reversed", Boolean.toString(pods.forwardRightReversed));
        p.setProperty("pod.strafe.reversed", Boolean.toString(pods.strafeReversed));
        if (pods.angle != 0 || pods.scale != 1) {
            put(p, "sensor.angle", Math.toDegrees(pods.angle));
            put(p, "sensor.scale", pods.scale);
        }
        if (pods.driveWheels != null) {
            for (int i = 0; i < 4; i++) {
                p.setProperty("encoder." + WHEELS[i] + ".reversed", Boolean.toString(pods.driveWheels.reversed[i]));
            }
            put(p, "encoder.inches.forward", pods.driveWheels.ahead);
            put(p, "encoder.inches.strafe", pods.driveWheels.sideways);
            put(p, "encoder.ticks.turn", pods.driveWheels.turning);
        }
        if (model.plain) p.setProperty(WHEEL_KIND, PLAIN);
        put(p, "drive.kS.forward", model.kSx);
        put(p, "drive.kS.strafe", model.kSy);
        put(p, "drive.kS.turn", model.kSw);
        put(p, "drive.kV.forward", model.kVx);
        put(p, "drive.kV.strafe", model.kVy);
        put(p, "drive.kV.turn", model.kVw);
        put(p, "drive.kA.forward", model.kAx);
        put(p, "drive.kA.strafe", model.kAy);
        put(p, "drive.kA.turn", model.kAw);
        put(p, "drive.maxAccel.forward", model.maxAccelX);
        put(p, "drive.maxAccel.strafe", model.maxAccelY);
        put(p, "drive.maxAccel.turn", model.maxAccelW);
        put(p, "drive.maxBrake.forward", model.maxBrakeX);
        put(p, "drive.maxBrake.strafe", model.maxBrakeY);
        put(p, "drive.latency", model.latency);
        double[] weight = {model.twist, model.weightAhead, model.weightLeft};
        for (int i = 0; i < 3; i++) if (weight[i] != 0) put(p, WEIGHT[i], weight[i]);
        if (model.batterySag > 0) put(p, "drive.batterySag", model.batterySag);
        put(p, "drive.holds", model.holds);
        if (hardestPush < Double.POSITIVE_INFINITY) put(p, "drive.maxPush", hardestPush);
        if (headingScale != 1) put(p, "heading.scale", headingScale);
        int i = 0;
        for (Map.Entry<String, CameraMount> e : cameras.entrySet()) {
            String k = "camera." + i++ + ".";
            p.setProperty(k + "name", e.getKey());
            put(p, k, e.getValue());
            if (camerasInCode.containsKey(e.getKey())) put(p, k + "code.", camerasInCode.get(e.getKey()));
        }
        i = 0;
        for (Map.Entry<String, Map<String, Double>> e : mechanisms.entrySet()) {
            String k = "mechanism." + i++ + ".";
            p.setProperty(k + "name", e.getKey());
            for (Map.Entry<String, Double> n : e.getValue().entrySet()) put(p, k + "number." + n.getKey(), n.getValue());
        }
        return p;
    }

    public static RobotCalibration fromProperties(Properties p) {
        boolean[] reversed = new boolean[4], currentUnknown = new boolean[4];
        for (int i = 0; i < 4; i++) {
            reversed[i] = flag(p, "motor." + WHEELS[i] + ".reversed");
            String current = "motor." + WHEELS[i] + ".currentUnknown";
            currentUnknown[i] = p.getProperty(current) != null && flag(p, current);
        }
        PodCalibration pods = new PodCalibration(
                number(p, "pod.forward.left"), number(p, "pod.forwardRight.left"), number(p, "pod.strafe.forward"),
                flag(p, "pod.forward.reversed"), flag(p, "pod.forwardRight.reversed"),
                flag(p, "pod.strafe.reversed"));
        if (p.getProperty("sensor.angle") != null) {
            pods = pods.pointing(Math.toRadians(number(p, "sensor.angle")), number(p, "sensor.scale"));
            if (!(pods.scale > 0)) throw new IllegalArgumentException("the scale of the sensor makes no sense");
        }
        boolean plain = PLAIN.equals(p.getProperty(WHEEL_KIND));
        if (p.getProperty("encoder.inches.forward") != null) {
            boolean[] backward = new boolean[4];
            for (int i = 0; i < 4; i++) backward[i] = flag(p, "encoder." + WHEELS[i] + ".reversed");
            DriveWheels wheels = new DriveWheels(backward, number(p, "encoder.inches.forward"), number(p, "encoder.inches.strafe"),
                    number(p, "encoder.ticks.turn"));
            if (!(wheels.ahead > 0 && (plain || wheels.sideways > 0) && wheels.turning > 0)) {
                throw new IllegalArgumentException("the numbers of the drive wheels make no sense");
            }
            pods = pods.with(wheels);
        }
        boolean older = p.getProperty("drive.holds") == null; // from before 0.6.0
        double latency = number(p, "drive.latency");
        if (older && latency > ON_A_HUB) latency -= HUB_TAKES;
        DriveModel model = new DriveModel(
                number(p, "drive.kS.forward"), number(p, "drive.kS.strafe"), number(p, "drive.kS.turn"),
                number(p, "drive.kV.forward"), number(p, "drive.kV.strafe"), number(p, "drive.kV.turn"),
                number(p, "drive.kA.forward"), number(p, "drive.kA.strafe"), number(p, "drive.kA.turn"),
                number(p, "drive.maxAccel.forward"), number(p, "drive.maxAccel.strafe"),
                number(p, "drive.maxAccel.turn"), number(p, "drive.maxBrake.forward"),
                number(p, "drive.maxBrake.strafe"), latency);
        double[] weight = new double[3];
        for (int i = 0; i < 3; i++) if (p.getProperty(WEIGHT[i]) != null) weight[i] = number(p, WEIGHT[i]);
        model = model.withWeight(weight[0], weight[1], weight[2]);
        if (p.getProperty("drive.batterySag") != null) model = model.withBatterySag(number(p, "drive.batterySag"));
        if (!older) model = model.withHolds(number(p, "drive.holds"));
        if (plain) model = model.withPlainWheels();
        if (!model.isPlausible()) throw new IllegalArgumentException("the drive numbers make no sense");
        Map<String, CameraMount> cameras = new LinkedHashMap<>(), camerasInCode = new LinkedHashMap<>();
        for (int i = 0; p.getProperty("camera." + i + ".name") != null; i++) {
            String k = "camera." + i + ".", name = p.getProperty(k + "name");
            cameras.put(name, mount(p, k));
            if (p.getProperty(k + "code.up") != null) camerasInCode.put(name, mount(p, k + "code."));
        }
        Map<String, Map<String, Double>> mechanisms = new LinkedHashMap<>();
        for (int i = 0; p.getProperty("mechanism." + i + ".name") != null; i++) {
            String k = "mechanism." + i + ".number.";
            Map<String, Double> numbers = new LinkedHashMap<>();
            for (String key : new TreeSet<>(p.stringPropertyNames())) {
                if (key.startsWith(k)) numbers.put(key.substring(k.length()), number(p, key));
            }
            mechanisms.put(p.getProperty("mechanism." + i + ".name"), numbers);
        }
        double scale = p.getProperty("heading.scale") == null ? 1 : number(p, "heading.scale");
        if (!(Math.abs(scale - 1) < 0.05)) throw new IllegalArgumentException("the heading correction makes no sense");
        double push = p.getProperty("drive.maxPush") == null ? Double.POSITIVE_INFINITY : number(p, "drive.maxPush");
        if (!(push > 0)) throw new IllegalArgumentException("the limit on acceleration makes no sense");
        String[][] motors = {motorNames(p, IN_CODE), motorNames(p, AT_WHEEL)};
        boolean tuned = flag(p, "tuned");
        return new RobotCalibration(reversed, currentUnknown, pods, model, cameras, camerasInCode, mechanisms, tuned, scale, push,
                p.getProperty("odometry"), tuned && !"2".equals(p.getProperty("version")), motors[0] == null ? null : motors);
    }

    /** All of it on one line, to paste into {@code calibration("...")} in Robot.java. */
    public String toText() {
        Properties p = toProperties();
        StringBuilder out = new StringBuilder();
        for (String key : new TreeSet<>(p.stringPropertyNames())) {
            String value = p.getProperty(key);
            if (!key.endsWith("name") && value.length() > 9 && value.indexOf('.') >= 0 && value.indexOf('E') < 0) {
                value = String.format(Locale.US, "%.6f", Double.parseDouble(value));
            }
            if (out.length() > 0) out.append("; ");
            out.append(key).append('=').append(value);
        }
        return out.toString();
    }

    /** Reads what {@link #toText} wrote, or the lines of the file on the hub. */
    public static RobotCalibration parse(String text) {
        Properties p = new Properties();
        for (String pair : text.split("[;\n]")) {
            int equals = pair.indexOf('=');
            if (equals > 0) p.setProperty(pair.substring(0, equals).trim(), pair.substring(equals + 1).trim());
        }
        return fromProperties(p);
    }

    private static void put(Properties p, String key, double value) {
        p.setProperty(key, Double.toString(value));
    }

    private static void put(Properties p, String key, CameraMount m) {
        put(p, key + "forward", m.forward);
        put(p, key + "left", m.left);
        put(p, key + "up", m.up);
        put(p, key + "yaw", m.yaw);
        put(p, key + "pitch", m.pitch);
        put(p, key + "roll", m.roll);
        put(p, key + "stretch", m.stretch);
    }

    private static CameraMount mount(Properties p, String key) {
        CameraMount m = new CameraMount(number(p, key + "forward"), number(p, key + "left"), number(p, key + "up"),
                number(p, key + "yaw"), number(p, key + "pitch"), number(p, key + "roll"));
        return p.getProperty(key + "stretch") == null ? m : m.stretched(number(p, key + "stretch"));
    }

    /** Four names, or null if one is missing. */
    private static String[] motorNames(Properties p, String kind) {
        String[] names = new String[4];
        for (int i = 0; i < 4; i++) {
            names[i] = p.getProperty("motor." + WHEELS[i] + kind);
            if (names[i] == null) return null;
        }
        return names;
    }

    private static double number(Properties p, String key) {
        String v = p.getProperty(key);
        if (v == null) throw new IllegalArgumentException("\"" + key + "\" is missing");
        return Double.parseDouble(v.trim());
    }

    private static boolean flag(Properties p, String key) {
        String v = p.getProperty(key);
        if (v == null) throw new IllegalArgumentException("\"" + key + "\" is missing");
        return Boolean.parseBoolean(v.trim());
    }

    /** Saves to a file, replacing it only once the new one is completely written. */
    public void save(File file) throws IOException {
        ByteArrayOutputStream out = new ByteArrayOutputStream();
        toProperties().store(out, "Lodestar calibration. Written by the tuning OpModes.");
        SafeFile.write(file, out.toByteArray());
    }

    /** Loads a file saved by {@link #save}. */
    public static RobotCalibration load(File file) throws IOException {
        Properties p = new Properties();
        try (InputStream in = new FileInputStream(file)) {
            p.load(in);
        }
        try {
            return fromProperties(p);
        } catch (IllegalArgumentException e) {
            throw new IOException(file + " is damaged: " + e.getMessage() + ". Run Auto Tune again.", e);
        }
    }
}
