package io.github.rejatkrishnan.lodestar.simulator;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.ftc.OwnOpMode;
import io.github.rejatkrishnan.lodestar.ftc.Screen;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.CancellationException;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeServices;

/**
 * An OpMode that a team has written in its own way. It runs as on a robot: on a thread of its own, and in real time, because its code may
 * sleep or look at the clock. Meanwhile, the simulator's own thread moves the world.
 */
final class OwnProgram implements OwnOpMode.World {
    /** Milliseconds that an OpMode has for ending after STOP. After that, FIRST's app restarts. */
    private static final int ENDS_WITHIN = 1000;

    /** Seconds until somebody is told that it has not asked for its robot. */
    private static final double ASKS_WITHIN = 3;

    /** Inches and degrees between where the robot is and where it thinks it is. No sensor is off by so much before START. */
    private static final double ELSEWHERE = 4;

    private final Simulator simulator;
    private final OpMode opMode;
    private final String name;
    private final Thread thread;
    private volatile OwnOpMode it;
    private volatile SimHardware world; // from robot.init(...) on
    private volatile LodestarRobot robot; // once it is connected
    private volatile boolean started, over, done, failed;
    private long steps; // that the world has made. Its lock is the world
    private double waited;

    OwnProgram(Simulator simulator, OpMode opMode, String name) {
        this.simulator = simulator;
        this.opMode = opMode;
        this.name = name;
        opMode.telemetry = Screen.onThePage();
        opMode.hardwareMap = new PretendHardware(this::heading);
        inside("internalOpModeServices", Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[] {OpModeServices.class},
                (self, method, args) -> {
                    if (method.getName().equals("requestOpModeStop")) done = true;
                    return null;
                }));
        thread = new Thread(this::run, name);
        thread.setDaemon(true);
    }

    /** INIT. */
    void init() {
        thread.start();
    }

    /** START. */
    void start() {
        started = true;
        inside("isStarted", true);
        try {
            Method wakesUp = OpMode.class.getSuperclass().getDeclaredMethod("internalOnStart"); // those in waitForStart()
            wakesUp.setAccessible(true);
            wakesUp.invoke(opMode);
        } catch (ReflectiveOperationException e) {
            throw new IllegalStateException("This version of the FTC SDK is not made as the simulator expects.", e);
        }
    }

    /** Moves the world. Everything else happens on other threads. */
    void step(double seconds) {
        if (opMode instanceof LinearOpMode) readClockAndGamepads();
        SimHardware its = world;
        if (its != null) {
            synchronized (its) {
                its.advance(seconds);
                steps++;
                its.notifyAll();
            }
            return;
        }
        double before = waited;
        waited += seconds;
        if (before >= ASKS_WITHIN || waited < ASKS_WITHIN) return;
        simulator.say(name + " has not called robot.init(...) yet. Until then, there is no robot to see. Call it in init(), or at the beginning"
                + " of runOpMode().");
    }

    /** STOP. Waits for the end of the OpMode, as FIRST's app does. */
    void stop() {
        over = true;
        inside("stopRequested", true);
        if (world != null) {
            synchronized (world) {
                world.notifyAll();
            }
        }
        if (opMode instanceof LinearOpMode) thread.interrupt();
        try {
            thread.join(ENDS_WITHIN);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
        if (thread.isAlive() && it != null) {
            simulator.say(name + " still runs a second after STOP. On a robot, FIRST's app would restart now. " + (opMode instanceof LinearOpMode
                    ? "Every loop in it has to end when opModeIsActive() is false." : "loop() has to return right away."));
        }
        if (it != null) it.end();
    }

    /** True once it has ended by itself, or an error has ended it. */
    boolean isDone() {
        return done;
    }

    boolean hasFailed() {
        return failed;
    }

    /** A {@code LinearOpMode} ends once it has nothing more to do. The others go on until somebody presses STOP. */
    boolean canFinish() {
        return opMode instanceof LinearOpMode;
    }

    boolean isReady() {
        LodestarRobot its = robot;
        return its != null && its.stage().equals("Ready for START");
    }

    /** What it is busy with. It may go on meanwhile. */
    List<Command> running() {
        List<Command> now = new ArrayList<>();
        for (Object each : robot.scheduler().running().toArray()) if (each != null) now.add((Command) each);
        return now;
    }

    Class<? extends OpMode> type() {
        return opMode.getClass();
    }

    boolean belongsTo(OpMode other) {
        return other == opMode;
    }

    // ---- On the thread of the OpMode ------------------------------------------------------------------------

    private void run() {
        try {
            if (opMode instanceof LinearOpMode) ((LinearOpMode) opMode).runOpMode();
            else runLoops();
        } catch (InterruptedException | CancellationException | OpModeManagerImpl.ForceStopException e) {
            // It was told to end.
        } catch (Exception | LinkageError | StackOverflowError | AssertionError e) {
            failed = true;
            if (robot != null) robot.crashed(e);
            simulator.sayWhy(name, e);
        }
        done = true;
    }

    /** FIRST's app does the same on a robot. */
    private void runLoops() throws InterruptedException {
        opMode.init();
        while (!started && !over) {
            call(opMode::init_loop);
            Thread.sleep(1);
        }
        if (started) call(opMode::start);
        while (started && !over) {
            call(opMode::loop);
            Thread.sleep(1);
        }
        call(opMode::stop);
    }

    private void call(Runnable part) {
        readClockAndGamepads();
        part.run();
        opMode.telemetry.update();
    }

    private void readClockAndGamepads() {
        opMode.time = opMode.getRuntime();
        simulator.readGamepads(opMode);
    }

    /** Gives it a robot in a new world. */
    void enter(OwnOpMode its, SimHardware newWorld) {
        it = its;
        world = newWorld;
    }

    @Override
    public RobotHardware hardware() {
        return world.shared();
    }

    @Override
    public void connected(LodestarRobot robot) {
        synchronized (world) {
            simulator.setUp(world, robot, opMode.getClass().isAnnotationPresent(TeleOp.class));
        }
    }

    @Override
    public void begin(LodestarRobot robot) {
        this.robot = robot;
        synchronized (world) {
            simulator.place(world, robot);
        }
        Thread guard = new Thread(() -> {
            while (robot.goOnAlone(!over)) next();
        }, "Lodestar guard");
        guard.setDaemon(true);
        guard.start();
    }

    /** The program may still say where the robot is, or which way it faces. People would put a real robot there. */
    @Override
    public void beforeStart() {
        if (robot.drive.isLost()) return;
        Pose says = robot.pose();
        synchronized (world) {
            Pose is = world.truePose();
            double turned = Math.abs(AngleUnit.normalizeDegrees(says.headingDegrees() - is.headingDegrees()));
            if (says.distanceTo(is) > ELSEWHERE || turned > ELSEWHERE) simulator.place(world, robot);
        }
    }

    @Override
    public boolean isStarted() {
        return started;
    }

    @Override
    public boolean isOver() {
        return over || done;
    }

    /** Waits until the world has moved. A real loop takes about as long, because it asks the hubs. */
    @Override
    public void next() {
        synchronized (world) {
            long before = steps;
            try {
                if (over) world.wait(1);
                while (steps == before && !over) world.wait();
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        }
    }

    private double heading() {
        SimHardware its = world;
        if (its == null) return 0;
        synchronized (its) {
            return its.truePose().headingDegrees();
        }
    }

    /** Sets something in an OpMode that only FIRST's app can reach. */
    private void inside(String field, Object value) {
        try {
            Field f = OpMode.class.getSuperclass().getDeclaredField(field);
            f.setAccessible(true);
            f.set(opMode, value);
        } catch (ReflectiveOperationException e) {
            throw new IllegalStateException("This version of the FTC SDK is not made as the simulator expects.", e);
        }
    }
}
