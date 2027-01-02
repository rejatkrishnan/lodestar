package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.WarmUp;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Commands;
import io.github.rejatkrishnan.lodestar.dashboard.Dashboard;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.mechanism.Mechanism;
import io.github.rejatkrishnan.lodestar.mechanism.PositionMotor;
import java.util.ArrayList;
import java.util.List;

/**
 * Runs a robot inside an OpMode that a team has written in its own way, without {@link LodestarAuto} or {@link LodestarTeleOp}. Teams don't
 * need this class. They call {@code robot.init(this)} and {@code robot.update()}.
 */
public final class OwnOpMode {
    /** Where the OpMode runs: on a robot, or in the simulator. */
    public interface World {
        RobotHardware hardware();

        /** What the Driver Station calls the OpMode, or null if only its class says that. */
        default String title() {
            return null;
        }

        /** The robot has found its hardware, and does not know yet where it is. */
        default void connected(LodestarRobot robot) {}

        /** The robot is ready for its first loop. From now on, another thread has to call {@link LodestarRobot#goOnAlone} over and over. */
        void begin(LodestarRobot robot);

        /** Called in each loop before START. */
        void beforeStart();

        boolean isStarted();

        /** True as soon as the OpMode has to end. */
        boolean isOver();

        /** Returns when it is time for the next loop. */
        void next();
    }

    /** Makes the world for an OpMode. */
    public interface Maker {
        World make(OwnOpMode it, LodestarRobot robot, OpMode opMode);
    }

    /** The simulator puts its own world here. */
    public static volatile Maker elsewhere;

    /** Seconds from one picture on the Driver Station to the next. */
    private static final double SCREEN_EVERY = 0.1;

    /** Driver control goes on from where the last OpMode has ended, unless that is longer ago than this. */
    private static final double RESUMES = 180;

    private final LodestarRobot robot;
    private final OpMode opMode;
    private final World world;
    private final boolean inBlocks; // a program from FIRST's Blocks editor
    private final boolean late;
    private final PressedButtons buttons = new PressedButtons();
    private boolean ready, started, begun, looping;
    private double nextScreen;
    private volatile boolean over;

    /**
     * Finds the robot's hardware and gets everything ready. Call it once INIT has been pressed.
     *
     * @param start where the robot starts, or null to go on from where the last OpMode has ended
     */
    public OwnOpMode(LodestarRobot robot, OpMode opMode, Pose start) {
        String name = opMode.getClass().getSimpleName();
        if (opMode instanceof LodestarOpMode) {
            throw new IllegalStateException(name + " gets its robot ready by itself. Take robot.init(...) out of it.");
        }
        this.robot = robot;
        this.opMode = opMode;
        inBlocks = name.equals("BlocksOpMode");
        late = opMode instanceof LinearOpMode && ((LinearOpMode) opMode).isStarted();
        if (start != null && !start.isFinite()) {
            throw new IllegalArgumentException("robot.init(this, start) in " + name + " got a start that is no place on the field: " + start);
        }
        Maker maker = elsewhere;
        if (maker == null && opMode.hardwareMap == null) {
            throw new IllegalStateException("Call robot.init(this) at the beginning of init() or runOpMode() in " + name
                    + ". Before that, an OpMode has no hardware.");
        }
        world = maker != null ? maker.make(this, robot, opMode) : new RealWorld(this, opMode);
        try {
            robot.showLive(opMode);
            Dashboard.showOpMode(world.title() != null ? world.title() : LodestarOpMode.title(opMode));
            robot.findsCameras();
            robot.connect(world.hardware());
            world.connected(robot);
            robot.scheduler().pauseButtons(true);
            robot.scheduler().holdBack(robot.drive);
            if (start == null) {
                robot.resume(RESUMES);
            } else {
                robot.drive.setPose(start);
                robot.drive.localization().farthestMove(LodestarAuto.FARTHEST_MOVE);
            }
        } catch (RuntimeException | Error e) { // such as a motor that is not in the configuration
            end();
            throw e;
        }
        world.begin(robot);
    }

    /**
     * Runs one loop, before START and after it.
     *
     * @return false as soon as the OpMode has to end
     */
    public boolean update() {
        if (over || world.isOver()) return false;
        if (isInCommand()) {
            throw new IllegalStateException("A command has called robot.update(), and that was running the command. Commands must not wait. Take"
                    + " robot.update(), robot.runAndWait(...) and robot.waitSeconds(...) out of them.");
        }
        looping = true;
        boolean ours = false;
        try {
            ours = robot.takeTurn();
            loop(false);
        } catch (RuntimeException | Error e) {
            robot.crashed(e);
            throw e;
        } finally {
            robot.giveBackTurn(ours);
            looping = false;
        }
        world.next();
        return !world.isOver();
    }

    /**
     * Runs one loop. If the program is busy with something else, another thread calls this.
     *
     * @param alone true if it does, and then no command may begin or end
     */
    public void loop(boolean alone) {
        looksForStart();
        buttons.look(robot, opMode.gamepad1, opMode.gamepad2);
        if (!started) {
            boolean was = ready;
            ready = robot.loopBeforeStart(robot.drive.placeSaid() != null, alone);
            if (started) return; // the other thread has seen START, because the program was busy in the middle of this loop
            if (ready && !was) isInPlace();
            world.beforeStart();
            return;
        }
        if (!alone) mayBegin();
        robot.loop(alone);
    }

    private void looksForStart() {
        if (started || !world.isStarted()) return;
        started = true;
        WarmUp.end();
        if (!ready) isInPlace();
        robot.started(robot.drive.placeSaid() != null);
    }

    /** Commands that drive may begin after START, but not while the gyro still calibrates. */
    private void mayBegin() {
        if (begun || robot.isCalibrating()) return;
        begun = true;
        robot.scheduler().pauseButtons(false);
        robot.scheduler().holdBack(null);
    }

    /** The program wants to start a command. After START it should begin right away, because nobody knows when the program runs a loop again. */
    public void startsCommand() {
        looksForStart();
        if (!started) return;
        if (opMode instanceof LinearOpMode && !isInCommand()) while (robot.isCalibrating() && update());
        mayBegin();
    }

    private boolean isInCommand() {
        return looping || robot.scheduler().working() != null;
    }

    /** What is wrong with the program itself, as far as anybody can tell before START. */
    public List<String> problems() {
        List<String> all = new ArrayList<>();
        if (late) {
            all.add("The robot could not get ready before START. Press START only once it says READY. If it never does, "
                    + (inBlocks ? "put the first block of Lodestar before the one that waits for START."
                            : "call robot.init(...) before waitForStart()."));
        }
        if (inBlocks) all.addAll(BlocksProgram.of((LinearOpMode) opMode).wrongNames(robot));
        return all;
    }

    /** Nobody has called {@link #update} for so long. Says so, and what the team should do about it, or null if nothing waits for that. */
    public String waitsForUpdate(String solong) {
        boolean linear = opMode instanceof LinearOpMode;
        if (linear && !robot.scheduler().hasMore()) return null;
        if (inBlocks) {
            return "Your program has used no block of Lodestar for " + solong + ", so the robot could not go on with what it does. Use"
                    + " lodestar.Auto.waitSeconds instead of sleep.";
        }
        return "robot.update() has not been called for " + solong + ", so no command can begin or end. "
                + (linear ? "Call it over and over in the loops that you write, and use robot.waitSeconds(...) instead of sleep(...)."
                : "Call it once in each loop(), and don't let loop() wait for anything.");
    }

    /** Nobody touches the robot any more, so it stands where the team has said. */
    private void isInPlace() {
        Pose place = robot.drive.placeSaid();
        if (place != null) robot.drive.setPose(place);
    }

    // ---- For linear OpModes ----------------------------------------------------------------------------------

    /** Runs one loop after another until START, and says on the Driver Station whether the robot is ready. */
    public void waitForStart() {
        needsLinear("waitForStart()", "FIRST's app calls start() for you.");
        while (!started && update()) {
            double now = robot.hardware().clock().seconds();
            if (now < nextScreen) continue;
            nextScreen = now + SCREEN_EVERY;
            opMode.telemetry.addLine(robot.status());
            String camera = robot.cameraProblem();
            if (camera != null) opMode.telemetry.addLine(camera);
            for (Mechanism m : robot.mechanisms()) {
                if (m instanceof PositionMotor && !((PositionMotor) m).isSetUp()) opMode.telemetry.addData(m.name(), m.status());
                if (m.problem() != null) opMode.telemetry.addLine(m.problem());
            }
            opMode.telemetry.update();
        }
    }

    /** Starts a command and runs one loop after another until it ends. */
    public void runAndWait(Command command) {
        needsLinear("runAndWait(...)", "Start the command with robot.run(...) and go on when its isRunning() is false.");
        runToItsEnd(command);
    }

    /** Runs one loop after another for so many seconds. */
    public void waitSeconds(double seconds) {
        needsLinear("waitSeconds(...)", "Put Commands.waitSeconds(...) into a sequence, and start that with robot.run(...).");
        runToItsEnd(Commands.waitSeconds(seconds));
    }

    private void runToItsEnd(Command command) {
        if (over || world.isOver()) return;
        robot.run(command);
        while (command.isRunning() && update());
    }

    private void needsLinear(String method, String instead) {
        if (opMode instanceof LinearOpMode) return;
        throw new IllegalStateException("robot." + method + " is only for a LinearOpMode. init() and loop() have to return at once. " + instead);
    }

    /** Ends everything. Another thread than the OpMode's own may call this. */
    public synchronized void end() {
        if (over) return;
        over = true;
        robot.close();
    }

    /** On a robot. FIRST's app tells it when START has been pressed, and when the OpMode has ended. */
    private static final class RealWorld implements World, OpModeManagerNotifier.Notifications {
        private final OwnOpMode it;
        private final OpMode opMode;
        private final FirstApp app = FirstApp.now();
        private final Body body;
        private final RobotHardware hardware;
        private volatile boolean started, over;

        RealWorld(OwnOpMode it, OpMode opMode) {
            this.it = it;
            this.opMode = opMode;
            app.tell(this);
            body = Body.of(opMode);
            hardware = body.hardware(it.robot);
        }

        @Override
        public RobotHardware hardware() {
            return hardware;
        }

        @Override
        public String title() {
            return body.title(app.active() == opMode ? app.activeName() : LodestarOpMode.title(opMode));
        }

        @Override
        public void connected(LodestarRobot robot) {
            body.connected(robot);
        }

        @Override
        public void begin(LodestarRobot robot) {
            body.begin(robot);
        }

        @Override
        public void beforeStart() {
            body.beforeStart(it.robot);
        }

        @Override
        public boolean isStarted() {
            return started || opMode instanceof LinearOpMode && ((LinearOpMode) opMode).isStarted();
        }

        @Override
        public boolean isOver() {
            // Whoever never asks FIRST's app for START after it has been pressed gets a warning from it at the end.
            if (opMode instanceof LinearOpMode) ((LinearOpMode) opMode).isStarted();
            return over || Guard.hasToStop(opMode);
        }

        @Override
        public void next() {
            body.next();
        }

        @Override
        public void onOpModePreInit(OpMode which) {}

        @Override
        public void onOpModePreStart(OpMode which) {
            if (which == opMode) started = true;
        }

        @Override
        public void onOpModePostStop(OpMode which) {
            if (which != opMode) return;
            over = true;
            app.forget(this);
            Throwable error = Guard.errorOf(opMode);
            try {
                if (error != null) it.robot.crashed(error);
                it.end();
            } catch (RuntimeException | Error e) {
                app.log(e, "The robot could not be closed");
            }
        }
    }
}
