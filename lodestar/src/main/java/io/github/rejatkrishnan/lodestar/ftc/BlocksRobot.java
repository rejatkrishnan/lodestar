package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.GoBildaOdometryPods;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.OpModeRegistrar;
import com.qualcomm.robotcore.util.RobotLog;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.Words;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.hardware.SafeFile;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.Mechanism;
import io.github.rejatkrishnan.lodestar.mechanism.PositionMotor;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.season.Game;
import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.zip.CRC32;
import org.firstinspires.ftc.robotcore.internal.opmode.OnBotJavaDeterminer;
import org.firstinspires.ftc.robotcore.internal.opmode.RegisteredOpModes;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

/**
 * A robot that a team has described with blocks. One Blocks program, mostly called "Robot Setup", says what the robot has and saves that on the
 * hub. All other programs make their robot from this file, and so do the tuning programs. Teams don't need this class.
 */
public final class BlocksRobot extends LodestarRobot {
    /** What the blocks have said, one after another: the name of each block, and behind it what was plugged into it. */
    static final class Description {
        /** The Blocks program that said it. */
        final String program;
        /** The check sum of that program when it said so, or 0 if nobody knows. */
        final long code;
        final List<String[]> blocks = new ArrayList<>();

        Description(String program, long code) {
            this.program = program;
            this.code = code;
        }

        void add(String block, Object... values) {
            String[] all = new String[values.length + 1];
            all[0] = block;
            for (int i = 0; i < values.length; i++) all[i + 1] = String.valueOf(values[i]).trim();
            blocks.add(all);
        }

        /** The last block with one of these names, or null. */
        private String[] last(List<String> names) {
            for (int i = blocks.size() - 1; i >= 0; i--) if (names.contains(blocks.get(i)[0])) return blocks.get(i);
            return null;
        }

        private String[] last(String name) {
            return last(Arrays.asList(name));
        }

        /** What is still missing for a robot, or null. */
        String missing() {
            if (last(WHEELS) == null) {
                return "Add the block lodestar.MyRobot.motors, or lodestar.MyRobot.tank for a robot with plain wheels instead of mecanum wheels. It says"
                        + " which motors drive the robot.";
            }
            if (last(ODOMETRY) == null) {
                return "Add one of the blocks lodestar.MyRobot.pinpoint, otos, twoWheels, threeWheels or driveEncoders. It says how the robot"
                        + " finds out where it is.";
            }
            return null;
        }
    }

    private static final List<String> WHEELS = Arrays.asList("motors", "tank");
    private static final List<String> ODOMETRY = Arrays.asList("pinpoint", "otos", "twoWheels", "threeWheels", "driveEncoders");

    /** The game that robots with blocks play. */
    static final Game SEASON = new Biobuzz();

    /** Tests put another folder here. */
    static File folder;

    private final Description says;

    BlocksRobot(Description says) {
        this.says = says;
        game(SEASON);
        for (String[] block : says.blocks) takes(block);
        // Some blocks say more about what others have set, no matter which of them comes first.
        for (String[] block : says.blocks) {
            if (block[0].equals("servos")) mechanism(block).servo();
            if (block[0].equals("encoder")) mechanism(block).encoder(block[2]);
        }
        String[] odometry = says.last(ODOMETRY), hardest = says.last("maxAcceleration"), place = says.last("odometryAt");
        if (hardest != null) tuning().maxAcceleration = above0(hardest, 1);
        if (place == null) return;
        double left = number(place, 1), inFront = number(place, 2);
        if (odometry != null && odometry[0].equals("otos")) otosAt(inFront, left);
        else odometryWheelsAt(left, inFront);
    }

    private void takes(String[] b) {
        switch (b[0]) {
            case "motors": motors(b[1], b[2], b[3], b[4]); break;
            case "tank": plainWheels(names(b[1]), names(b[2])); break;
            case "axleAt": axleAt(number(b, 1)); break;
            case "pinpoint": pinpoint(b[1], wheels(b[2])); break;
            case "otos": otos(b[1]); break;
            case "twoWheels": twoWheels(b[1], b[2], wheels(b[3])); break;
            case "threeWheels": threeWheels(b[1], b[2], b[3], wheels(b[4])); break;
            case "driveEncoders": driveEncoders(); break;
            case "size": size(above0(b, 1), above0(b, 2)); break;
            case "webcam": webcam(b[1], mount(b)); break;
            case "limelight": limelight(b[1], mount(b)); break;
            case "launcher": // less than 0 is for an encoder that counts backward
                add(new Flywheel(names(b[1])).ticksPerTurn(number(b, 2) < 0 ? number(b, 2) : above0(b, 2)));
                break;
            case "lift": add(PositionMotor.lift(names(b[1]))); break;
            case "arm": add(PositionMotor.arm(names(b[1]))); break;
            case "turret": add(PositionMotor.turret(names(b[1]))); break;
            case "responsiveness": tuning().responsiveness = above0(b, 1); break;
            case "noCableCheck": noCableCheck(); break;
            case "noDashboard": noDashboard(); break;
            default: break; // see above, or a newer version of Lodestar has written the file
        }
    }

    /** One motor on each side, or two. */
    private void plainWheels(String[] left, String[] right) {
        if (left.length != right.length || left.length > 2) {
            throw new IllegalArgumentException("In the block lodestar.MyRobot.tank, write one motor for each side, or two for each side with a comma in"
                    + " between.");
        }
        if (left.length == 1) tank(left[0], right[0]);
        else tank(left[0], right[0], left[1], right[1]);
    }

    /** The lift, the arm or the turret that a block says more about. */
    private PositionMotor mechanism(String[] block) {
        Mechanism its = BlocksProgram.find(block[1], this);
        if (its instanceof PositionMotor) return (PositionMotor) its;
        throw new IllegalArgumentException("The block lodestar.MyRobot." + block[0] + " says something about \"" + block[1] + "\", but this robot has no"
                + " lift, arm or turret with that name.");
    }

    OdometryPod wheels(String name) {
        String[] own = says.last("otherWheels"), distance = says.last("correctDistance");
        OdometryPod its = own != null ? OdometryPod.wheel(above0(own, 1), above0(own, 2))
                : name.equals(GoBildaOdometryPods.goBILDA_SWINGARM_POD.name()) ? OdometryPod.GOBILDA_SWINGARM : OdometryPod.GOBILDA_4_BAR;
        return distance != null ? its.corrected(above0(distance, 1), above0(distance, 2)) : its;
    }

    private static CameraMount mount(String[] b) {
        return CameraMount.at(number(b, 2), number(b, 3), number(b, 4)).yawLeft(number(b, 5)).pitchUp(number(b, 6));
    }

    private static double number(String[] block, int i) {
        return Double.parseDouble(block[i]);
    }

    /** Something that a robot can't have none of, such as its length. */
    private static double above0(String[] block, int i) {
        double value = number(block, i);
        if (value > 0) return value;
        throw new IllegalArgumentException("Each number in the block lodestar.MyRobot." + block[0] + " has to be more than 0.");
    }

    /** One motor, or several with commas in between. */
    static String[] names(String motors) {
        List<String> all = new ArrayList<>();
        for (String each : motors.split(",")) if (!each.trim().isEmpty()) all.add(each.trim());
        return all.isEmpty() ? new String[] {""} : all.toArray(new String[0]);
    }

    /** The Blocks program that describes this robot. */
    public String program() {
        return says.program;
    }

    // ---- On the hub --------------------------------------------------------------------------------------------

    /** Where Lodestar keeps its files on the hub. */
    static File folder() {
        return folder != null ? folder : new File(AppUtil.FIRST_FOLDER, "lodestar");
    }

    private static File file() {
        return new File(folder(), "robot.txt");
    }

    /** Where FIRST's app keeps what a Blocks program does. */
    static File codeOf(String program) {
        return new File(folder != null ? folder : AppUtil.BLOCK_OPMODES_DIR, program + ".js");
    }

    /** What a Blocks program does right now, or "" if there is none with this name. */
    static String code(String program) {
        try {
            return new String(read(codeOf(program)), "UTF-8");
        } catch (IOException e) {
            return "";
        }
    }

    /** The check sum of that, or 0 if there is no such program. */
    static long checkSum(String program) {
        String code = code(program);
        if (code.isEmpty()) return 0;
        CRC32 sum = new CRC32();
        for (int i = 0; i < code.length(); i++) {
            sum.update(code.charAt(i) >> 8);
            sum.update(code.charAt(i));
        }
        return sum.getValue();
    }

    static boolean isSaved() {
        return file().isFile();
    }

    /** The robot that somebody has described with blocks, as it is written down on the hub. */
    static BlocksRobot saved() {
        if (!isSaved()) {
            throw new IllegalStateException("Lodestar does not know your robot yet. Make a Blocks program that says what it has with the blocks of"
                    + " lodestar.MyRobot, the last one being lodestar.MyRobot.save, and press INIT for it once.");
        }
        try {
            return new BlocksRobot(load());
        } catch (IOException | RuntimeException e) {
            log(e, "The robot could not be read from " + file());
            throw new IllegalStateException("What Lodestar knows about your robot got lost. Press INIT for your program that ends with"
                    + " lodestar.MyRobot.save again.");
        }
    }

    /** True if somebody has changed the program that describes the robot, but has not run it since then. */
    public boolean isOutdated() {
        long now = says.code == 0 ? 0 : checkSum(says.program);
        return now != 0 && now != says.code;
    }

    private static Description load() throws IOException {
        Description all = null;
        for (String line : new String(read(file()), "UTF-8").split("\n")) {
            if (line.isEmpty() || line.startsWith("#")) continue;
            String[] parts = line.split("\t", -1);
            for (int i = 0; i < parts.length; i++) parts[i] = parts[i].replace("\\t", "\t").replace("\\n", "\n").replace("\\b", "\\");
            if (parts[0].equals("program")) all = new Description(parts[1], Long.parseLong(parts[2]));
            else if (all != null) all.blocks.add(parts);
        }
        if (all == null) throw new IOException("It does not say which program has written it.");
        return all;
    }

    /** Writes it down for all other programs. */
    static void save(Description robot) throws IOException {
        StringBuilder all = new StringBuilder("# Your robot, as the Blocks program below has described it. To change it, change that and press"
                + " INIT.\n");
        List<String[]> lines = new ArrayList<>();
        lines.add(new String[] {"program", robot.program, String.valueOf(robot.code)});
        lines.addAll(robot.blocks);
        for (String[] line : lines) {
            for (int i = 0; i < line.length; i++) {
                if (i > 0) all.append('\t');
                all.append(line[i].replace("\\", "\\b").replace("\t", "\\t").replace("\n", "\\n"));
            }
            all.append('\n');
        }
        SafeFile.write(file(), all.toString().getBytes("UTF-8"));
    }

    /** For somebody who wants to know more than what the Driver Station says. */
    static void log(Throwable e, String what) {
        if (OwnOpMode.elsewhere == null) RobotLog.ee("Lodestar", e, what);
    }

    static byte[] read(File file) throws IOException {
        byte[] all = new byte[(int) file.length()];
        try (InputStream in = new FileInputStream(file)) {
            for (int n = 0, more; n < all.length; n += more) {
                more = in.read(all, n, all.length - n);
                if (more < 0) return Arrays.copyOf(all, n);
            }
        }
        return all;
    }

    // ---- The tuning programs -------------------------------------------------------------------------------------

    /**
     * FIRST's app calls this when it starts. Once a robot has been described with blocks, the tuning programs are on the Driver Station, too.
     * Teams that write Java have a Tuning.java for that.
     */
    @OpModeRegistrar
    public static void register(OpModeManager manager) {
        if (!isSaved()) return;
        TuningOpModes.addAll(manager);
        if (TuningOpModes.isInJava()) return;
        try {
            Words.robotIsIn(load().program);
        } catch (IOException | RuntimeException e) {
            log(e, "The robot could not be read from " + file());
            return;
        }
        FirstApp.opens(BlocksRobot::saved);
    }

    /**
     * The same as soon as somebody has described the robot for the first time.
     *
     * @return false if that takes a restart of the robot
     */
    static boolean showTuningPrograms() {
        if (OwnOpMode.elsewhere != null) return true;
        try {
            RegisteredOpModes all = RegisteredOpModes.getInstance();
            if (all.getOpModeMetadata(TuningOpModes.AUTO_TUNE) != null) return true;
            if (!OnBotJavaDeterminer.isExternalLibraries(BlocksRobot.class)) TuningOpModes.addAll(all); // Lodestar is a part of the app
            all.setExternalLibrariesChanged(); // then the app calls register, and tells the Driver Station
            return true;
        } catch (RuntimeException | LinkageError e) {
            log(e, "The tuning programs could not be added");
            return false;
        }
    }
}
