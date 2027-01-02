package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import io.github.rejatkrishnan.lodestar.Lodestar;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.WarmUp;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Commands;
import io.github.rejatkrishnan.lodestar.dashboard.Dashboard;
import io.github.rejatkrishnan.lodestar.dashboard.LastRun;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.PoseEstimator;
import io.github.rejatkrishnan.lodestar.mechanism.Mechanism;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/** What {@link LodestarAuto} and {@link LodestarTeleOp} have in common. */
public abstract class LodestarOpMode extends LinearOpMode {
    /** Seconds from one picture on the Driver Station to the next. */
    private static final double SCREEN_EVERY = 0.1;

    LodestarOpMode() {}

    private LodestarRobot robot;
    private final Screen screen = new Screen();
    private double nextTelemetry, nextLook;
    private boolean ready, started, hasDriverStation;
    private final PressedButtons buttons = new PressedButtons();

    /** True from the first loop after START in which the robot may move. */
    boolean begun;

    /** Says which robot this OpMode drives: {@code private final Robot robot = use(new Robot());} */
    protected final <R extends LodestarRobot> R use(R newRobot) {
        robot = newRobot;
        newRobot.findsCameras();
        return newRobot;
    }

    /**
     * Adds your own lines to the Driver Station. It is called ten times a second, so there is no need to
     * call {@code telemetry.update()}.
     */
    protected void show(Telemetry telemetry) {}

    /**
     * Your own code between INIT and START, for example to choose something with a gamepad. It is called ten times a second, and must
     * return right away. Paths and commands exist by then, so they have to look up the choice when their turn comes:
     *
     * <pre>{@code
     * private double delay;
     *
     * @Override
     * protected void beforeStart(Telemetry telemetry) {
     *     if (gamepad1.dpadUpWasPressed()) delay++;
     *     if (gamepad1.dpadDownWasPressed() && delay > 0) delay--;
     *     telemetry.addData("Wait before driving, in seconds (dpad up, down)", delay);
     * }
     *
     * // and in plan():  waitSeconds(() -> delay),
     * }</pre>
     */
    protected void beforeStart(Telemetry telemetry) {}

    /**
     * Your own code that has to run on every loop, from START on. It must return right away. Start a command from here
     * with {@code robot.run(command)}.
     */
    protected void everyLoop() {}

    // ---- Building blocks for commands, so an OpMode needs no extra imports ------------------------------

    /** Runs commands one after another. */
    protected static Command sequence(Command... commands) {
        return Commands.sequence(commands);
    }

    /** Runs commands at the same time and finishes when all of them have. */
    protected static Command together(Command... commands) {
        return Commands.together(commands);
    }

    /** Runs commands at the same time, and stops the rest as soon as one finishes. */
    protected static Command race(Command... commands) {
        return Commands.race(commands);
    }

    /** Runs some code once. The code must return right away. */
    protected static Command run(Runnable action) {
        return Commands.run(action);
    }

    /** Does nothing for a number of seconds, without holding up anything else. */
    protected static Command waitSeconds(double seconds) {
        return Commands.waitSeconds(seconds);
    }

    /** The same, for a time that is chosen later, see {@link #beforeStart}. */
    protected static Command waitSeconds(DoubleSupplier seconds) {
        return Commands.waitSeconds(seconds);
    }

    /** Waits for a condition. Add {@code .timeout(seconds)} so a broken sensor cannot stop the auto. */
    protected static Command waitUntil(BooleanSupplier condition) {
        return Commands.waitUntil(condition);
    }

    /** Runs one of two commands, chosen when its turn comes. */
    protected static Command either(BooleanSupplier condition, Command ifTrue, Command ifFalse) {
        return Commands.either(condition, ifTrue, ifFalse);
    }

    /** The robot this OpMode drives. The simulator uses this. */
    public final LodestarRobot robot() {
        if (robot == null) {
            throw new IllegalStateException("Add this line to " + getClass().getSimpleName()
                    + ":  private final Robot robot = use(new Robot());");
        }
        return robot;
    }

    /** Its name on the Driver Station. */
    String title() {
        return title(this);
    }

    static String title(OpMode opMode) {
        Class<?> type = opMode.getClass();
        Autonomous auto = type.getAnnotation(Autonomous.class);
        TeleOp teleOp = type.getAnnotation(TeleOp.class);
        String name = auto != null ? auto.name() : teleOp != null ? teleOp.name() : "";
        return name.isEmpty() ? type.getSimpleName() : name;
    }

    /** Sets up commands before the match. */
    public abstract void prepare();

    /** Called when START is pressed. */
    public abstract void begin();

    /** True if people put the robot in a known place before START. */
    boolean startsInAKnownPlace() {
        return false;
    }

    /** Called when nobody touches the robot any more, so that it stands in its place now. */
    void isInPlace() {}

    /**
     * Runs one loop between INIT and START.
     *
     * @return true when the robot is ready for START
     */
    public final boolean tickBeforeStart() {
        boolean was = ready;
        buttons.look(robot(), gamepad1, gamepad2);
        ready = robot().loopBeforeStart(startsInAKnownPlace());
        if (ready && !was) isInPlace();
        if (robot().hardware().isSimulated()) lookAtTheScreen();
        return ready;
    }

    /** START has been pressed. */
    public final void startPressed() {
        started = true;
        if (!ready) isInPlace();
        robot().started(startsInAKnownPlace());
    }

    /** Runs one loop of the match. Nothing moves before the gyro has calibrated, but that is nearly always done by then. */
    public final void tick() {
        if (!begun && !robot().isCalibrating()) {
            begun = true;
            begin();
        }
        if (begun) everyLoop();
        buttons.look(robot(), gamepad1, gamepad2);
        robot().loop();
        if (robot().hardware().isSimulated()) lookAtTheScreen();
    }

    /** Lets the simulator show what would be on the Driver Station. A mistake in {@link #show} is found there, too. */
    private void lookAtTheScreen() {
        double now = robot().hardware().clock().seconds();
        if (hasDriverStation || now < nextLook) return;
        nextLook = now + SCREEN_EVERY;
        write(null);
    }

    /** @param driverStation where the OpMode's own lines go, or null if there is none */
    private void write(Telemetry driverStation) {
        boolean copy = driverStation == null || Dashboard.isWatched();
        Telemetry to = copy ? screen.over(driverStation) : driverStation;
        if (begun) show(to);
        else if (!started) beforeStart(to);
        if (!started && LastRun.trouble() != null) to.addLine("Last run, " + LastRun.opMode() + ": " + LastRun.trouble());
        if (!started && LastRun.rounds() != null) to.addLine("Last run, " + LastRun.opMode() + ": " + LastRun.rounds());
        if (copy) Dashboard.showLines(screen.lines());
    }

    @Override
    public final void runOpMode() {
        LodestarRobot r = robot();
        Body body = Body.of(this);
        hasDriverStation = true;
        try {
            telemetry.addLine("Lodestar " + Lodestar.VERSION + ": getting ready. Keep the robot still.");
            telemetry.update();
            r.showLive(this);
            Dashboard.showOpMode(body.title(title()));
            r.connect(body.hardware(r));
            body.connected(r);
            telemetry.setMsTransmissionInterval(100);
            prepare();
            body.begin(r);
            boolean hasPages = r.hardware().hasPages();
            while (opModeInInit()) {
                tickBeforeStart();
                body.beforeStart(r);
                if (telemetryDue()) {
                    telemetry.addLine(r.status());
                    if (r.odometryProblem() != null) telemetry.addLine(r.odometryProblem());
                    if (Lodestar.pushed() != null) telemetry.addLine("Your code is from your push at " + Lodestar.pushed() + ".");
                    if (!hasPages) telemetry.addLine("Lodestar's web pages are off. \"" + TuningOpModes.WEB_PAGES + "\" switches them on.");
                    write(telemetry);
                    describe(r);
                    telemetry.update();
                }
                body.next();
            }
            WarmUp.end();
            if (isStopRequested()) return;
            startPressed();
            while (opModeIsActive()) {
                tick();
                if (telemetryDue()) {
                    if (r.notReady() != null) telemetry.addLine(r.notReady());
                    write(telemetry);
                    describe(r);
                    telemetry.update();
                }
                body.next();
            }
        } catch (RuntimeException | Error e) {
            r.crashed(e);
            throw e;
        } finally {
            r.close();
        }
    }

    private boolean telemetryDue() {
        double now = getRuntime();
        if (now < nextTelemetry && nextTelemetry - now < 1) return false;
        nextTelemetry = now + SCREEN_EVERY;
        return true;
    }

    private void describe(LodestarRobot r) {
        Pose p = r.pose();
        PoseEstimator e = r.drive.localization();
        String how = r.odometryProblem() == null ? "" : r.drive.isBlind() ? ", not measured any more" : ", by the drive wheels";
        if (r.drive.isLost()) telemetry.addData("Position", "not known" + r.drive.untilItKnows());
        else telemetry.addData("Position" + (e.isGuess() ? ", counted from INIT" : "") + how, "x %.1f  y %.1f  heading %.1f", p.x, p.y,
                    p.headingDegrees());
        if (!r.drive.cameras().isEmpty()) {
            String tags = r.drive.tagsInView() + (r.drive.tagsInView() == 1 ? " tag" : " tags") + " in view";
            if (r.drive.isLost()) telemetry.addData("Camera", tags);
            else telemetry.addData("Camera", "%s, %d used, %d ignored, sure to %.1f in", tags, e.accepted(), e.rejected(),
                        e.positionUncertainty());
            if (r.cameraProblem() != null) telemetry.addLine(r.cameraProblem());
            if (r.cameraFound() != null) telemetry.addLine(r.cameraFound());
        }
        int changed = Dashboard.changedValues();
        if (changed > 0) telemetry.addData("Dashboard", "%d numbers differ from the code", changed);
        telemetry.addData("Loop", "%.0f per second, battery %.1f V", r.loopRate(), r.drive.voltage());
        List<Command> running = r.scheduler().running();
        for (int i = 0; i < running.size(); i++) telemetry.addData("Running", running.get(i).toString());
        for (Mechanism m : r.mechanisms()) {
            String status = m.status();
            if (status != null) telemetry.addData(m.name(), status);
            if (m.problem() != null) telemetry.addLine(m.problem());
        }
    }
}
