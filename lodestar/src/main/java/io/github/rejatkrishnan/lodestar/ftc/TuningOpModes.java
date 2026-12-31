package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManager;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.WarmUp;
import io.github.rejatkrishnan.lodestar.Words;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.dashboard.Dashboard;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.hardware.Storage;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.Odometry;
import io.github.rejatkrishnan.lodestar.localization.TagCamera;
import io.github.rejatkrishnan.lodestar.mechanism.Mechanism;
import io.github.rejatkrishnan.lodestar.mechanism.TuningConsole;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.tuning.AutoTuner;
import io.github.rejatkrishnan.lodestar.tuning.CameraCalibrator;
import io.github.rejatkrishnan.lodestar.tuning.Question;
import io.github.rejatkrishnan.lodestar.tuning.RobotCheck;
import io.github.rejatkrishnan.lodestar.tuning.TurnCheck;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.function.Function;
import java.util.function.Supplier;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta;
import org.firstinspires.ftc.robotcore.internal.opmode.RegisteredOpModes;

/**
 * The tuning programs, which appear on the Driver Station under "Lodestar". Add them to a project once:
 *
 * <pre>{@code
 * public class Tuning {
 *     @OpModeRegistrar
 *     public static void register(OpModeManager manager) {
 *         TuningOpModes.register(manager, Robot::new);
 *     }
 * }
 * }</pre>
 */
public final class TuningOpModes {
    static final String AUTO_TUNE = "Lodestar 1: Auto Tune", CALIBRATE_CAMERA = "Lodestar 4: Calibrate Camera",
            TUNE_MECHANISMS = "Lodestar 5: Tune Mechanisms", WEB_PAGES = "Lodestar 6: Web Pages On or Off", CHECK_ROBOT = "Lodestar 7: Check Robot";

    /** Makes the team's robot, or null if no Robot.java has said how. */
    static Supplier<? extends LodestarRobot> maker;

    private TuningOpModes() {}

    /** Adds the tuning programs to the Driver Station's list. */
    public static void register(OpModeManager manager, Supplier<? extends LodestarRobot> robot) {
        maker = robot;
        addAll(manager);
        FirstApp.opens(robot);
    }

    static void addAll(OpModeManager manager) {
        if (!(manager instanceof TeamCode.Listing) && areThere()) return;
        manager.register(meta(AUTO_TUNE), AutoTune.class);
        manager.register(meta("Lodestar 2: Test Drive"), TestDrive.class);
        manager.register(meta("Lodestar 3: Test Path"), TestPath.class);
        manager.register(meta(CALIBRATE_CAMERA), CalibrateCamera.class);
        manager.register(meta(TUNE_MECHANISMS), TuneMechanisms.class);
        manager.register(meta(WEB_PAGES), WebPages.class);
        manager.register(meta(CHECK_ROBOT), CheckRobot.class);
    }

    /** A robot that somebody has once described with blocks has them, too. If they came twice, FIRST's app would complain. */
    private static boolean areThere() {
        if (OwnOpMode.elsewhere != null) return false;
        try {
            return RegisteredOpModes.getInstance().getOpModeMetadata(AUTO_TUNE) != null;
        } catch (RuntimeException | LinkageError e) {
            return false; // this is a laptop
        }
    }

    private static OpModeMeta meta(String name) {
        return new OpModeMeta.Builder()
                .setName(name).setGroup("Lodestar").setFlavor(OpModeMeta.Flavor.TELEOP).build();
    }

    /** Finds the robot's hardware. Tests put a simulated robot here. */
    static Function<HardwareMap, RobotHardware> hardware = FtcHardware::new;

    /** True if the team has a Robot.java. What it says counts, and not what somebody has described with blocks. */
    static boolean isInJava() {
        return maker != null;
    }

    /** The team's robot, no matter how it is described. Each program needs a new one. */
    static LodestarRobot newRobot() {
        return isInJava() ? maker.get() : BlocksRobot.saved();
    }

    /** Waits for START, and practices meanwhile. If the app still loads something after that, these programs would measure something wrong. */
    private static void waitForStart(LinearOpMode program) {
        WarmUp.begin();
        program.waitForStart();
        WarmUp.end();
        for (int i = 0; i < 250 && WarmUp.isLoading() && !program.isStopRequested(); i++) program.sleep(20);
    }

    /** Tells which buttons somebody has just pressed. */
    private static final class Buttons {
        private boolean yes, no, up, down, left, right;

        TuningConsole.Keys read(Gamepad pad) {
            TuningConsole.Keys k = new TuningConsole.Keys();
            k.yes = pad.a && !yes;
            k.no = pad.b && !no;
            k.up = pad.dpad_up && !up;
            k.down = pad.dpad_down && !down;
            k.left = pad.dpad_left && !left;
            k.right = pad.dpad_right && !right;
            k.stick = Math.abs(pad.left_stick_y) < 0.08 ? 0 : -pad.left_stick_y;
            yes = pad.a;
            no = pad.b;
            up = pad.dpad_up;
            down = pad.dpad_down;
            left = pad.dpad_left;
            right = pad.dpad_right;
            return k;
        }
    }

    /** What the Driver Station shows, and the buttons that somebody presses. */
    private static final class Screen {
        private final LinearOpMode program;
        private final Clock clock;
        private final Buttons buttons = new Buttons();
        private double lastShown = -1;
        private String shown = "";

        Screen(LinearOpMode program, LodestarRobot robot) {
            this.program = program;
            clock = robot.hardware().clock();
        }

        /** Each loop of the console runs this once. Several consoles share this screen and its buttons. */
        TuningConsole running(Runnable loop) {
            return new TuningConsole() {
                @Override
                public Keys loop(String... lines) {
                    if (!program.opModeIsActive()) throw new Stopped();
                    loop.run();
                    display(lines);
                    return buttons.read(program.gamepad1);
                }

                @Override
                public double seconds() {
                    return clock.seconds();
                }
            };
        }

        void display(String... lines) {
            StringBuilder all = new StringBuilder();
            for (String line : lines) all.append(line).append('\n');
            String text = all.toString();
            // Sending text to the Driver Station is slow, so do it a few times a second.
            if (text.equals(shown) || clock.seconds() - lastShown <= 0.15) return;
            shown = text;
            lastShown = clock.seconds();
            for (String line : lines) program.telemetry.addLine(line);
            program.telemetry.update();
        }
    }

    /** Measures the robot and saves the result. */
    public static final class AutoTune extends LinearOpMode {
        @Override
        public void runOpMode() {
            LodestarRobot robot = newRobot();
            try {
                Dashboard.showOpMode("Auto Tune");
                robot.connect(hardware.apply(hardwareMap));
                robot.needsOdometry();
                robot.hardware().clearWarnings(); // they are about the old tuning
                robot.drive.useCameras(false);
                telemetry.addLine("AUTO TUNE");
                telemetry.addLine();
                telemetry.addLine("Clear a strip of the floor, 3 tiles long and 2 tiles wide.");
                telemetry.addLine("Put the robot in the middle, so that its front looks along the strip.");
                telemetry.addLine("It will drive by itself for about a minute. Press STOP to end it at any time.");
                Odometry.RawPods wheels = robot.drive.odometry().raw();
                if (wheels != null && wheels.optical) {
                    telemetry.addLine("Have some tape and a tape measure ready. The robot stops twice. Once you measure how far it has driven,"
                            + " and once you line it up with the tape.");
                    telemetry.addLine("The OTOS has to sit 10 mm above the tiles, and the yellow tape on its lens has to be gone.");
                }
                if (wheels != null && wheels.ticks != null) {
                    telemetry.addLine("Have some tape and a tape measure ready. The robot stops twice and asks how far it has driven.");
                    telemetry.addLine("Without odometry wheels it knows less well where it is. Leave more room at the sides if you can.");
                }
                telemetry.addLine();
                telemetry.addData("Battery", "%.1f V%s", robot.drive.voltage(),
                        robot.drive.voltage() < 12.3 ? "  (charge it first for the best result)" : "");
                telemetry.addLine("Press START when everyone is clear.");
                telemetry.update();
                TuningOpModes.waitForStart(this);
                if (isStopRequested()) return;

                AutoTuner tuner = new AutoTuner(robot);
                Buttons buttons = new Buttons();
                List<String> shown = null;
                try {
                    while (opModeIsActive() && !tuner.step()) {
                        TuningConsole.Keys pressed = buttons.read(gamepad1);
                        Question question = tuner.question();
                        if (question != null) question.press(pressed);
                        List<String> lines = question != null ? question.lines() : Collections.singletonList(tuner.label());
                        if (lines.equals(shown)) continue;
                        shown = lines;
                        telemetry.addData("Tuning", "%d%%", Math.round(100 * tuner.progress()));
                        for (String line : lines) telemetry.addLine(line);
                        telemetry.update();
                    }
                } finally {
                    tuner.stop();
                }
                if (!opModeIsActive()) return;

                if (tuner.problem() != null) {
                    telemetry.addLine("TUNING STOPPED");
                    telemetry.addLine();
                    telemetry.addLine(tuner.problem());
                } else {
                    robot.saveCalibration(tuner.result());
                    telemetry.addLine("DONE. The result is saved on the robot.");
                    telemetry.addLine();
                    for (String line : tuner.summary()) telemetry.addLine(line);
                    telemetry.addLine();
                    telemetry.addLine("Next: run \"Lodestar 2: Test Drive\".");
                }
                telemetry.update();
                while (opModeIsActive()) idle();
            } finally {
                robot.close();
            }
        }
    }

    /** Drives by hand and shows the position, to check that it is right. */
    public static final class TestDrive extends LodestarTeleOp {
        private final LodestarRobot robot = use(newRobot());
        private TurnCheck turns;
        private String saved;

        @Override
        String title() {
            return "Test Drive";
        }

        @Override
        protected void bindings() {
            robot.drive.useCameras(false); // this is about the odometry alone
            robot.drive.setPose(Pose.of(0, 0, 90));
            driveWith(gamepad1);
            when(() -> gamepad1.a).onPress(robot.drive.goTo(0, 0, 90));
            when(() -> gamepad1.b).onPress(() -> {
                robot.drive.setPose(Pose.of(0, 0, 90));
                turns.begin();
            });
            when(() -> gamepad1.x).whileHeld(robot.drive.holdPosition());
            when(() -> gamepad1.y).onPress(() -> saved = turns.linedUp());
        }

        @Override
        protected void everyLoop() {
            if (turns == null) turns = new TurnCheck(robot); // counts from START, not from INIT
        }

        @Override
        protected void show(Telemetry telemetry) {
            telemetry.addLine("Left stick moves, right stick turns. Up on the stick is away from you.");
            telemetry.addLine("A: drive back to where it started   B: call this spot the start   X: hold still");
            telemetry.addLine("Y: make the heading exact, after ten turns and lined up just as it started");
            telemetry.addLine();
            telemetry.addData("Turns since the start", "%.2f", Math.abs(turns.turns()));
            if (saved != null) telemetry.addLine(saved);
            telemetry.addLine("Hands off now. To push or turn it by hand, press INIT, wait for READY, and do not press START.");
            if (robot.turningPoint() != null) telemetry.addLine(robot.turningPoint());
        }
    }

    /** Drives a path out and back, over and over, and shows how closely it follows. */
    public static final class TestPath extends LodestarAuto {
        private final LodestarRobot robot = use(newRobot());
        private double worst, worstHeading, end;
        private int laps;

        @Override
        String title() {
            return "Test Path";
        }

        @Override
        protected Pose startPose() {
            return Pose.of(0, 0, 90);
        }

        @Override
        protected Command plan() {
            robot.drive.useCameras(false);
            Path out = Path.from(startPose()).curveTo(0, 24, 24, 24).lineTo(44, 24).turnTo(180).build();
            Path back = Path.from(out.end()).lineTo(24, 24).curveTo(0, 24, 0, 0).turnTo(90).build();
            return sequence(
                    robot.drive.follow(out), waitSeconds(2), run(() -> measure(out)),
                    robot.drive.follow(back), waitSeconds(2), run(() -> measure(back)),
                    run(() -> laps++)).repeatedly();
        }

        private void measure(Path path) {
            end = robot.pose().distanceTo(path.end());
        }

        @Override
        protected void everyLoop() {
            if (robot.drive.follower().distanceRemaining() > 0) {
                worst = Math.max(worst, Math.abs(robot.drive.follower().positionError()));
                worstHeading = Math.max(worstHeading, Math.abs(robot.drive.follower().headingErrorDegrees()));
            }
            if (gamepad1.b) worst = worstHeading = 0;
        }

        @Override
        protected void show(Telemetry telemetry) {
            telemetry.addLine("Needs 5 feet to the right and 3 feet ahead. It stops for 2 seconds at each end.");
            telemetry.addLine("B: start measuring again.");
            telemetry.addData("Laps", laps);
            telemetry.addData("Furthest from the path", "%.2f in", worst);
            telemetry.addData("Furthest from the heading", "%.1f deg", worstHeading);
            telemetry.addData("Last stop, by its own measurement", "%.2f in off", end);
        }
    }

    /** Measures exactly where a camera points, by looking at a tag while the robot moves. */
    public static final class CalibrateCamera extends LinearOpMode {
        @Override
        public void runOpMode() {
            LodestarRobot robot = newRobot();
            try {
                Dashboard.showOpMode("Calibrate Camera");
                robot.connect(hardware.apply(hardwareMap));
                robot.needsOdometry();
                robot.drive.useCameras(false);
                String missing = robot.drive.cameras().isEmpty()
                        ? "There is no camera in " + Words.robot() + ". Add " + Words.code("webcam(...) or limelight(...)",
                                "lodestar.MyRobot.webcam or lodestar.MyRobot.limelight") + " first." : robot.notReady();
                if (missing != null) {
                    telemetry.addLine(missing);
                    telemetry.update();
                    waitForStart();
                    return;
                }
                int chosen = 0;
                boolean was = false;
                TagCamera camera = robot.drive.cameras().get(0);
                CameraCalibrator calibrator = new CameraCalibrator(robot, camera);
                String place = robot.game() == null ? null : robot.game().cameraPlace();
                while (opModeInInit()) {
                    robot.loop();
                    if (gamepad1.a && !was) {
                        chosen = (chosen + 1) % robot.drive.cameras().size();
                        camera = robot.drive.cameras().get(chosen);
                        calibrator = new CameraCalibrator(robot, camera);
                    }
                    was = gamepad1.a;
                    telemetry.addLine("The robot finds out where its camera sits. It moves and turns by itself for about 20 seconds.");
                    telemetry.addLine(place != null ? place : "Point the camera at a tag, 3 to 5 feet away.");
                    telemetry.addLine("Leave 2 feet of space all around the robot.");
                    telemetry.addLine();
                    if (robot.drive.cameras().size() > 1) telemetry.addData("Camera (A: next)", camera.name());
                    String off = calibrator.place();
                    boolean silent = camera.lastPicture() == Double.NEGATIVE_INFINITY;
                    telemetry.addLine(silent ? "The camera has sent no picture yet." : off != null ? off : "It stands well. Press START.");
                    telemetry.update();
                }
                if (isStopRequested()) return;
                calibrator = new CameraCalibrator(robot, camera);
                robot.run(calibrator.moves());
                while (opModeIsActive() && !calibrator.isFinished()) {
                    robot.loop();
                    calibrator.look();
                    telemetry.addData("Pictures used", calibrator.count());
                    telemetry.update();
                }
                if (!opModeIsActive()) return;
                CameraMount found = calibrator.solve();
                double other = calibrator.otherHeight();
                if (found == null) {
                    telemetry.addLine(calibrator.problem());
                } else {
                    robot.saveCamera(camera.name(), found);
                    telemetry.addLine("DONE. The result is saved on the robot.");
                    telemetry.addLine(CameraCalibrator.describe(found));
                    if (calibrator.note() != null) telemetry.addLine(calibrator.note());
                    if (Math.abs(found.stretch) > 0.03) {
                        telemetry.addLine(String.format(Locale.US, "Through its lens everything looks %.0f%% too %s."
                                + " Lodestar now takes that into account.", 100 * Math.abs(found.stretch),
                                found.stretch > 0 ? "near" : "far"));
                    }
                    telemetry.addData("Typical error", "%.2f in", calibrator.error());
                }
                if (found != null && !Double.isNaN(other)) {
                    telemetry.addLine(String.format(Locale.US, "Is that height right? If it is %.1f in, press B.", other));
                }
                telemetry.update();
                while (opModeIsActive()) {
                    if (found != null && !Double.isNaN(other) && gamepad1.b) {
                        found = found.atHeight(other);
                        robot.saveCamera(camera.name(), found);
                        telemetry.addLine("DONE. The other height is saved on the robot.");
                        telemetry.addLine(CameraCalibrator.describe(found));
                        telemetry.update();
                        other = Double.NaN;
                    }
                    idle();
                }
            } finally {
                robot.close();
            }
        }
    }

    /** Tunes flywheels, lifts, arms, turrets, servos and rollers, one at a time. */
    public static final class TuneMechanisms extends LinearOpMode {
        @Override
        public void runOpMode() {
            LodestarRobot robot = newRobot();
            try {
                Dashboard.showOpMode("Tune Mechanisms");
                robot.connect(hardware.apply(hardwareMap));
                robot.drive.useCameras(false);
                telemetry.addLine("TUNE MECHANISMS");
                telemetry.addLine();
                telemetry.addLine("Put the robot on blocks or hold it, so that a moving arm cannot tip it over.");
                telemetry.addLine("Press START, then choose what to tune.");
                telemetry.update();
                TuningOpModes.waitForStart(this);
                TuningConsole screen = new Screen(this, robot).running(robot::loop);
                int chosen = 0;
                while (opModeIsActive()) {
                    List<Mechanism> all = robot.mechanisms();
                    if (all.isEmpty()) {
                        screen.loop("There are no mechanisms in " + Words.robot() + " yet. Add one, such as",
                                Words.code("add(PositionMotor.lift(\"lift\"))", "lodestar.MyRobot.lift"));
                        continue;
                    }
                    List<String> lines = new ArrayList<>();
                    lines.add("What do you want to tune?");
                    lines.add("");
                    for (int i = 0; i < all.size(); i++) {
                        String name = all.get(i).name();
                        boolean done = robot.calibration().mechanisms.containsKey(name);
                        lines.add((i == chosen ? "> " : "   ") + name + (done ? "   (tuned)" : ""));
                    }
                    lines.add("");
                    lines.add("D-pad up and down: choose    A: tune it    B: forget its tuning");
                    TuningConsole.Keys k = screen.loop(lines.toArray(new String[0]));
                    if (k.down) chosen = (chosen + 1) % all.size();
                    if (k.up) chosen = (chosen + all.size() - 1) % all.size();
                    Mechanism m = all.get(chosen);
                    if (k.no) robot.saveCalibration(robot.calibration().withMechanism(m.name(), null));
                    if (k.yes) tune(robot, m, screen);
                }
            } catch (TuningConsole.Stopped e) {
                // STOP was pressed. close() below turns everything off.
            } finally {
                robot.close();
            }
        }

        private static void tune(LodestarRobot robot, Mechanism m, TuningConsole screen) {
            try {
                Map<String, Double> numbers = m.doTune(screen);
                if (numbers == null) {
                    screen.waitForYes("\"" + m.name() + "\" has nothing to tune.", "", "A: go back");
                } else {
                    robot.saveCalibration(robot.calibration().withMechanism(m.name(), numbers));
                }
            } catch (TuningConsole.Problem e) {
                screen.waitForYes("STOPPED", "", e.getMessage(), "", "A: go back");
            }
        }
    }

    /** Finds loose cables and broken parts before a match, while the robot stands on something. */
    public static final class CheckRobot extends LinearOpMode {
        @Override
        public void runOpMode() {
            LodestarRobot robot = newRobot();
            try {
                Dashboard.showOpMode("Check Robot");
                robot.connect(hardware.apply(hardwareMap));
                robot.drive.useCameras(false);
                Screen screen = new Screen(this, robot);
                RobotCheck check = new RobotCheck(robot, screen::running, () -> gamepad1.rumbleBlips(1));
                while (opModeInInit()) {
                    robot.loopBeforeStart(true);
                    screen.display(check.before().toArray(new String[0]));
                }
                if (isStopRequested()) return;
                robot.started(false);
                check.run();
                String[] result = check.result();
                TuningConsole last = screen.running(robot::loop); // goes on, so that lifts and arms stay where they are
                while (opModeIsActive()) last.loop(result);
            } catch (TuningConsole.Stopped e) {
                // STOP was pressed. close() below turns everything off.
            } finally {
                robot.close();
            }
        }
    }

    /**
     * Switches the web pages off, and on again. The rules of a competition allow none on a robot's Wi-Fi, and nobody should have to change code
     * there.
     */
    public static final class WebPages extends LinearOpMode {
        @Override
        public void runOpMode() {
            LodestarRobot robot = newRobot();
            Words.robotIsIn(robot instanceof BlocksRobot ? ((BlocksRobot) robot).program() : null);
            Storage hub = FirstApp.now().storage();
            boolean on = hub.hasPages();
            if (!robot.hasDashboard()) {
                telemetry.addLine("Lodestar's web pages are OFF, because of " + Words.code("noDashboard()", "lodestar.MyRobot.noDashboard") + " in "
                        + Words.robot() + ". This program can't switch them on.");
            } else if (on) {
                telemetry.addLine("Lodestar's web pages are ON.");
                telemetry.addLine(Dashboard.ADDRESS);
                telemetry.addLine();
                telemetry.addLine("The rules of a competition don't allow them on the robot's Wi-Fi.");
                telemetry.addLine("Press START to switch them OFF.");
            } else {
                telemetry.addLine("Lodestar's web pages are OFF, as a competition wants it.");
                telemetry.addLine();
                telemetry.addLine("Press START to switch them ON.");
            }
            telemetry.update();
            waitForStart();
            if (isStopRequested() || !robot.hasDashboard()) return;

            if (on) Dashboard.close(); // first of all, in case the hub can't remember it
            hub.switchPages(!on);
            if (on) {
                telemetry.addLine("DONE. Lodestar's web pages are OFF now, and they stay off, also when you turn the robot off and on.");
                telemetry.addLine();
                telemetry.addLine("The numbers that you have saved on the dashboard still count, and the robot still writes down every run.");
                telemetry.addLine("After the competition, run this program again.");
            } else {
                FirstApp.opens(TuningOpModes::newRobot);
                telemetry.addLine("DONE. Lodestar's web pages are ON now.");
                telemetry.addLine(Dashboard.ADDRESS);
                telemetry.addLine();
                telemetry.addLine("Switch them off again before the next competition.");
            }
            telemetry.update();
            while (opModeIsActive()) idle();
        }
    }
}
