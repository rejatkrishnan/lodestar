package io.github.rejatkrishnan.lodestar.simulator;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.dashboard.Dashboard;
import io.github.rejatkrishnan.lodestar.dashboard.LastRun;
import io.github.rejatkrishnan.lodestar.ftc.LodestarAuto;
import io.github.rejatkrishnan.lodestar.ftc.LodestarOpMode;
import io.github.rejatkrishnan.lodestar.ftc.LodestarTeleOp;
import io.github.rejatkrishnan.lodestar.ftc.OwnOpMode;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.sim.LiveWorld;
import io.github.rejatkrishnan.lodestar.sim.MemoryLogs;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.tuning.AutoTuner;
import java.io.File;
import java.io.IOException;
import java.lang.reflect.Constructor;
import java.lang.reflect.InvocationTargetException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.CancellationException;
import java.util.concurrent.ConcurrentLinkedQueue;

/**
 * Runs TeamCode's OpModes on this computer. It drives a simulated robot with real motor, battery, wheel
 * slip and camera behavior, and shows it on the dashboard.
 */
public final class Simulator implements Dashboard.Runner {
    private static final double LOOP = 0.010;

    /** How long an autonomous may take, and how long a robot may take to get ready for it, in seconds. */
    private static final double AUTONOMOUS = 30, GETS_READY = 15;

    /** So many files that did not compile are listed. */
    private static final int MOST_SHOWN = 12;

    /** How often to look whether a file was saved, in milliseconds. */
    private static final int LOOK_AGAIN = 700;

    /** So many numbers say what one gamepad does. */
    private static final int KEYS = 20;

    /** So many runs are kept for the page about them. */
    private static final int RUNS = 20;

    private final RobotCode code;
    private final Map<Class<?>, RobotCalibration> tuned = new HashMap<>();
    private final Map<Class<?>, LodestarRobot> robots = new HashMap<>(); // for planning paths
    private final Set<String> told = new HashSet<>(); // whatever has to be said only once
    private final ConcurrentLinkedQueue<Runnable> todo = new ConcurrentLinkedQueue<>();
    private final MemoryLogs logs = new MemoryLogs(RUNS);

    private LodestarOpMode opMode; // the one that runs, or null
    private volatile OwnProgram own; // or this one, if a team has written it in its own way
    private volatile SimHardware hardware; // of the latest one
    private volatile SimHardware last; // the same, but it also stays while the next one begins
    private boolean started, redTipped, withPage = true;
    private double running; // seconds since START
    private double startedAt; // by the clock of the simulated world
    private long nextStep = System.nanoTime();
    private volatile String keys = "";
    private volatile List<String> troubles = Collections.emptyList();

    private Simulator(File folder) {
        code = new RobotCode(folder);
        OwnOpMode.elsewhere = (it, robot, opMode) -> {
            SimHardware world = worldFor(robot); // the first time, this takes a while
            OwnProgram program = own;
            if (program == null || !program.belongsTo(opMode)) throw new CancellationException("Somebody has pressed STOP.");
            program.enter(it, new LiveWorld(world));
            hardware = world;
            return program;
        };
    }

    /** @param args TeamCode's src/main/java, and "autos" in front to only try every autonomous once */
    public static void main(String[] args) throws Exception {
        boolean onlyAutos = args[0].equals("autos");
        File folder = new File(args[args.length - 1]);
        Simulator s = new Simulator(folder);
        s.code.refresh();
        System.out.println();
        s.sayWhatIsMissing();
        if (s.opModes().isEmpty()) {
            System.err.println("No OpMode that uses a Lodestar robot was found in " + folder);
            System.exit(1);
        }
        if (onlyAutos) System.exit(s.tryAutos() ? 0 : 1);
        if (!Dashboard.serveSimulator(s)) {
            System.err.println("Is the simulator already running in another window? Stop that one first.");
            System.exit(1);
        }
        System.out.println("The simulator is running. Open http://localhost:" + Dashboard.PORT + " in a browser.");
        System.out.println("Draw paths at http://localhost:" + Dashboard.PORT + "/paths");
        System.out.println("See what the last runs did at http://localhost:" + Dashboard.PORT + "/runs");
        System.out.println("OpModes: " + s.opModes());
        System.out.println("When you change your code, save it and press Init again. Press Ctrl+C to stop.");
        Thread watcher = new Thread(s::watch, "Lodestar code");
        watcher.setDaemon(true);
        watcher.start();
        s.runForever();
    }

    /** Shows the files that did not compile, so that nobody wonders where an OpMode is. */
    private void sayWhatIsMissing() {
        List<String> files = code.leftOut();
        if (files.isEmpty()) return;
        System.out.println("These files are not in the simulator, because they could not be compiled for this computer:");
        for (String each : files.subList(0, Math.min(MOST_SHOWN, files.size()))) System.out.println("  " + each);
        if (files.size() > MOST_SHOWN) System.out.println("  and " + (files.size() - MOST_SHOWN) + " more");
        System.out.println();
    }

    /** Compiles changes as soon as they are saved, so that Init does not have to wait for it. */
    private void watch() {
        try {
            while (true) {
                Thread.sleep(LOOK_AGAIN);
                refresh();
            }
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    /** Takes in what has changed in the code. Runs on any thread. */
    private synchronized void refresh() {
        List<String> before = code.mistakes();
        try {
            boolean fresh = code.refresh();
            if (fresh) {
                tuned.clear();
                robots.clear();
                System.out.println("Loaded the changed code.");
            }
            if (!fresh && code.mistakes().equals(before)) return;
        } catch (IOException | RuntimeException e) {
            System.err.println(e.getMessage());
            return;
        }
        if (!code.mistakes().isEmpty()) System.out.println("This has to be right before the simulator can use the changed code:");
        for (String each : code.mistakes()) System.out.println("  " + each);
        todo.add(() -> Dashboard.serveSimulator(this)); // shows it on the page
    }

    // ---- Buttons on the page. They run on another thread, so they only leave a note. ----------------------

    @Override
    public List<String> opModes() {
        return new ArrayList<>(code.opModes().keySet());
    }

    @Override
    public void init(String name) {
        todo.add(() -> begin(name));
    }

    @Override
    public void start() {
        todo.add(() -> {
            if (opMode == null && own == null || started) return;
            started = true;
            running = 0;
            startedAt = hardware == null ? 0 : hardware.sim.seconds();
            if (own != null) own.start();
            else opMode.startPressed();
        });
    }

    @Override
    public void stop() {
        todo.add(this::end);
    }

    @Override
    public List<String> tricks() {
        return Arrays.asList("Push the robot", "Tip red HIVE", "Other robots", "Balls");
    }

    @Override
    public void trick(String name) {
        todo.add(() -> {
            SimHardware world = hardware;
            if (world == null) return;
            LodestarRobot robot = opMode != null ? opMode.robot() : own == null ? null : own.robot();
            synchronized (world) {
                if (name.startsWith("Push")) {
                    double way = Math.random() * 2 * Math.PI;
                    world.sim.bump(45 * Math.cos(way), 45 * Math.sin(way), 2 * Math.random() - 1);
                } else if (name.startsWith("Other")) {
                    if (!world.others.isEmpty()) world.others.clear();
                    else if (robot != null) world.crowd(3, robot.obstacles(), robot.length(), robot.width());
                } else if (name.startsWith("Balls")) {
                    if (!world.loose.all.isEmpty()) world.loose.all.clear();
                    else if (robot != null) world.scatter(robot);
                } else if (world.field != null) {
                    redTipped = !redTipped;
                    Biobuzz.lean(world.field, redTipped, false);
                }
            }
        });
    }

    @Override
    public void keys(String held) {
        keys = held;
    }

    @Override
    public List<String> troubles() {
        return troubles;
    }

    /** Tells people about something that is wrong with the program, here and on the page. Any thread may call this. */
    void say(String trouble) {
        System.out.println(trouble);
        show(trouble);
    }

    /** The same for an error in the team's code. */
    void sayWhy(String program, Throwable e) {
        e.printStackTrace();
        String advice = "";
        if (e instanceof LinkageError || "Stub!".equals(e.getMessage())) {
            advice = " This needs a real robot. Leave it out in the simulator:  if (!robot.hardware().isSimulated()) { ... }";
            System.err.println(advice.trim());
        }
        show(program + " has ended with an error. " + LodestarRobot.whatHappened(e) + advice);
    }

    private synchronized void show(String trouble) {
        List<String> all = new ArrayList<>(troubles);
        all.add(trouble);
        troubles = all;
        if (withPage) todo.add(() -> Dashboard.serveSimulator(this));
    }

    // ---- The path maker. It asks on another thread, too. ---------------------------------------------------

    @Override
    public List<String> files() {
        return code.files();
    }

    @Override
    public String read(String file) {
        return code.read(file);
    }

    @Override
    public String write(String file, String before, String after) {
        String problem = code.write(file, before, after);
        if (problem == null) refresh();
        return problem;
    }

    @Override
    public List<String> mistakes() {
        return code.mistakes();
    }

    /** The robot of the OpMode in this file, or the one that most OpModes use. */
    @Override
    public synchronized LodestarRobot robot(String file) {
        String name = file.substring(file.lastIndexOf('/') + 1).replace(".java", "");
        Map<Class<?>, Integer> uses = new HashMap<>();
        LodestarRobot best = null;
        int most = 0;
        for (Class<? extends OpMode> type : code.opModes().values()) {
            LodestarRobot its = robots.get(type);
            if (its == null) {
                try {
                    its = LodestarOpMode.class.isAssignableFrom(type) ? ((LodestarOpMode) make(type)).robot() : make(code.robotOf(type));
                } catch (ReflectiveOperationException | RuntimeException | LinkageError e) {
                    continue; // pressing Init shows what is wrong with it
                }
                robots.put(type, its);
            }
            if (isFrom(type, name)) return its;
            int count = uses.merge(its.getClass(), 1, Integer::sum);
            if (count <= most) continue;
            most = count;
            best = its;
        }
        return best;
    }

    private static boolean isFrom(Class<?> type, String name) {
        for (Class<?> c = type; c != null; c = c.getSuperclass()) {
            for (Class<?> around = c; around != null; around = around.getEnclosingClass()) {
                if (around.getSimpleName().equals(name)) return true;
            }
        }
        return false;
    }

    @Override
    public RobotCalibration calibration(LodestarRobot robot) {
        try {
            return calibrationFor(robot);
        } catch (RuntimeException e) {
            return null;
        }
    }

    // ---- Every autonomous once ------------------------------------------------------------------------------

    /** Whether it ends after 30 seconds on the Driver Station. A LodestarAuto can also be a TeleOp there, which does not end. */
    private static boolean isAutonomous(Class<?> type) {
        return type.isAnnotationPresent(Autonomous.class) && !LodestarTeleOp.class.isAssignableFrom(type);
    }

    /**
     * Runs them without the page. Those that extend LodestarAuto run as quickly as this computer can, the others in real time. Returns false
     * if one of them did not finish.
     */
    private boolean tryAutos() throws InterruptedException {
        withPage = false;
        boolean fine = true;
        List<String> results = new ArrayList<>();
        for (String name : opModes()) {
            Class<?> type = code.opModes().get(name);
            if (!isAutonomous(type)) continue;
            List<String> before = logs.names();
            String problem = LodestarAuto.class.isAssignableFrom(type) ? tryOnce(name) : tryOwn(name);
            Pose p = problem == null ? hardware.truePose() : null;
            String how = running < AUTONOMOUS ? "finished after %4.1f s at" : "stood after the %.0f s at"; // loop() goes on until STOP
            results.add(String.format(Locale.US, "  %-28s ", name) + (problem != null ? problem : String.format(Locale.US,
                    how + " x %.1f, y %.1f, heading %.1f", running, p.x, p.y, p.headingDegrees())));
            fine &= problem == null;
            List<String> hits = hardware == null ? Collections.emptyList() : hardware.newHits(startedAt);
            end();
            String trouble = logs.names().equals(before) ? null : LastRun.trouble();
            if (trouble != null && !trouble.startsWith("The 30 seconds were over")) results.add("      " + trouble); // that is said
            for (String hit : hits) results.add("      " + hit);
        }
        System.out.println();
        for (String line : results) System.out.println(line);
        return fine;
    }

    private static final String DID_NOT_START = "DID NOT START. The reason is above.", HAS_FAILED = "STOPPED WITH AN ERROR. It is above.",
            NOT_FINISHED = "NOT FINISHED after 30 seconds. Still running: ";

    /** Returns what went wrong, or null. */
    private String tryOnce(String name) {
        begin(name);
        if (opMode == null) return DID_NOT_START;
        LodestarAuto auto = (LodestarAuto) opMode;
        try {
            for (int i = 0; i < 1000 && !auto.tickBeforeStart(); i++) hardware.advance(LOOP);
            auto.startPressed();
            startedAt = hardware.sim.seconds();
            do {
                auto.tick();
                hardware.advance(LOOP);
                running = hardware.sim.seconds() - startedAt;
                if (running > AUTONOMOUS) return NOT_FINISHED + auto.robot().scheduler().running();
            } while (!auto.isFinished());
            return null;
        } catch (RuntimeException | LinkageError | StackOverflowError | AssertionError e) {
            sayWhy(name, e);
            return HAS_FAILED;
        }
    }

    /** The same for one that a team has written in its own way. */
    private String tryOwn(String name) throws InterruptedException {
        System.out.println("Running " + name + " in real time...");
        begin(name);
        OwnProgram program = own;
        if (program == null) return DID_NOT_START;
        for (double waited = 0; waited < GETS_READY && !program.isReady() && !program.isDone(); waited += LOOP) step();
        started = true;
        startedAt = hardware == null ? 0 : hardware.sim.seconds();
        program.start();
        while (running < AUTONOMOUS && !program.isDone()) step();
        if (program.hasFailed()) return HAS_FAILED;
        if (hardware == null) return "HAS NOT CALLED robot.init(this, start), so nothing drives.";
        if (program.isDone() || !program.canFinish()) return null;
        List<Command> stillRuns = program.running(); // many programs go on until STOP although they have nothing more to do
        return stillRuns.isEmpty() ? null : NOT_FINISHED + stillRuns;
    }

    // ---- Running -------------------------------------------------------------------------------------------

    private void begin(String name) {
        end();
        refresh();
        Class<? extends OpMode> type = code.opModes().get(name);
        if (type == null) return;
        started = redTipped = false;
        running = 0;
        hardware = null;
        if (!troubles.isEmpty()) {
            troubles = Collections.emptyList();
            if (withPage) Dashboard.serveSimulator(this);
        }
        try {
            OpMode next = make(type);
            next.gamepad1 = new Gamepad();
            next.gamepad2 = new Gamepad();
            if (next instanceof LodestarOpMode) {
                opMode = (LodestarOpMode) next;
                begin(opMode, name);
            } else {
                own = new OwnProgram(this, next, name);
                own.init();
            }
        } catch (InvocationTargetException e) {
            sayWhy(name, e.getCause()); // from its constructor
        } catch (ReflectiveOperationException | RuntimeException | LinkageError e) {
            sayWhy(name, e);
            opMode = null;
        }
    }

    private void begin(LodestarOpMode opMode, String name) {
        LodestarRobot robot = opMode.robot();
        hardware = worldFor(robot);
        robot.showLive(opMode);
        Dashboard.showOpMode(name);
        robot.connect(hardware);
        hardware.setUp(robot, opMode instanceof LodestarTeleOp);
        opMode.prepare();
        hardware.placeAtItsStart(robot);
    }

    /** Makes a new world for a robot. It moves like the team's own one if the code has its tuning. */
    private SimHardware worldFor(LodestarRobot robot) {
        RobotCalibration its = calibrationFor(robot);
        SimHardware world = its == robot.calibrationInCode() ? SimHardware.like(robot, its, 1) : new SimHardware(SimConfig.typical(robot), 1);
        world.surround(robot);
        world.logs = logs;
        world.saveCalibration(its);
        if (last != null) world.saveValues(last.loadValues()); // like a real robot, it still has what somebody has saved on the page
        last = world;
        if (!withPage) robot.hideDashboard();
        return world;
    }

    private static <T> T make(Class<T> type) throws ReflectiveOperationException {
        Constructor<T> c = type.getDeclaredConstructor();
        c.setAccessible(true); // FIRST's app would refuse an OpMode that is not public, but a robot need not be
        return c.newInstance();
    }

    /** The tuning in the code, if it fits. Without one, a typical robot is tuned the first time, exactly as a real one is tuned. */
    private synchronized RobotCalibration calibrationFor(LodestarRobot robot) {
        String name = robot.getClass().getSimpleName();
        RobotCalibration its = robot.calibrationInCode();
        String problem = its == null ? null : robot.whyNotReady(its);
        if (its != null && problem == null) {
            sayOnce("The simulated " + name + " moves like yours, because the code has its tuning.");
            return its;
        }
        RobotCalibration known = tuned.get(robot.getClass());
        if (known != null) return known;
        if (problem != null) sayOnce("The simulator can't use the tuning in " + name + ", so a typical robot drives. " + problem);
        boolean first = sayOnce("Tuning the simulated " + name + "..."); // after a change in the code it is the same again
        SimHardware workshop = new SimHardware(SimConfig.typical(robot), 1);
        LodestarRobot subject;
        try {
            subject = make(robot.getClass());
        } catch (ReflectiveOperationException e) {
            throw new IllegalStateException("The simulator has to make a robot of its own to tune it, with new "
                    + robot.getClass().getSimpleName() + "().", e);
        }
        subject.hideDashboard();
        subject.connect(workshop);
        AutoTuner tuner = new AutoTuner(subject);
        while (!tuner.step()) workshop.advance(LOOP);
        subject.close();
        if (first) for (String line : tuner.summary()) System.out.println("  " + line);
        if (tuner.result() == null) throw new IllegalStateException(tuner.problem());
        tuned.put(robot.getClass(), tuner.result());
        return tuner.result();
    }

    private boolean sayOnce(String text) {
        boolean first = told.add(text);
        if (first) System.out.println(text);
        return first;
    }

    private void end() {
        if (opMode != null) opMode.robot().close();
        if (own != null) own.stop();
        opMode = null;
        own = null;
        started = false;
    }

    void readGamepads(OpMode of) {
        readKeys(of.gamepad1, 0);
        readKeys(of.gamepad2, KEYS);
    }

    /**
     * Gives a gamepad what is pressed on the page. It gets that in the same way as on a robot, so {@code aWasPressed()} and the names of
     * a PlayStation's buttons work, too.
     *
     * @param first where its numbers begin in {@link #keys}
     */
    private void readKeys(Gamepad to, int first) {
        String[] all = keys.split(" ");
        float[] v = new float[KEYS];
        for (int i = 0; i < KEYS && first + i < all.length; i++) if (!all[first + i].isEmpty()) v[i] = Float.parseFloat(all[first + i]);
        Gamepad g = new Gamepad();
        g.left_stick_x = v[0];
        g.left_stick_y = v[1];
        g.right_stick_x = v[2];
        g.a = v[3] != 0;
        g.b = v[4] != 0;
        g.x = v[5] != 0;
        g.y = v[6] != 0;
        g.left_bumper = v[7] != 0;
        g.right_bumper = v[8] != 0;
        g.right_stick_y = v[9];
        g.left_trigger = v[10];
        g.right_trigger = v[11];
        g.dpad_up = v[12] != 0;
        g.dpad_down = v[13] != 0;
        g.dpad_left = v[14] != 0;
        g.dpad_right = v[15] != 0;
        g.start = v[16] != 0;
        g.back = v[17] != 0;
        g.left_stick_button = v[18] != 0;
        g.right_stick_button = v[19] != 0;
        to.fromByteArray(g.toByteArray());
    }

    private void runForever() throws InterruptedException {
        while (true) {
            Runnable r;
            while ((r = todo.poll()) != null) r.run();
            boolean isOver = step();
            if (started && running > AUTONOMOUS && isAutonomous(own != null ? own.type() : opMode.getClass())) isOver = true;
            if (isOver) end();
        }
    }

    /** In an autonomous, nobody means to drive into something. A driver sees it. */
    private void sayWhatItHit() {
        if (!withPage || !started || hardware == null || !isAutonomous(own != null ? own.type() : opMode.getClass())) return;
        for (String hit : hardware.newHits(startedAt)) say(hit);
    }

    /** One loop, in real time. Returns true if the program has ended. */
    private boolean step() throws InterruptedException {
        boolean isOver = false;
        if (own != null) {
            own.step(LOOP);
            isOver = own.isDone();
        } else if (opMode != null) {
            try {
                readGamepads(opMode);
                if (started) opMode.tick();
                else opMode.tickBeforeStart();
                hardware.advance(LOOP);
            } catch (RuntimeException | LinkageError | StackOverflowError | AssertionError e) {
                sayWhy(Dashboard.opMode(), e);
                isOver = true;
            }
        }
        if (started) running += LOOP;
        sayWhatItHit();
        nextStep += (long) (LOOP * 1e9);
        long wait = nextStep - System.nanoTime();
        if (wait > 0) Thread.sleep(wait / 1000000, (int) (wait % 1000000));
        else nextStep = System.nanoTime();
        return isOver;
    }
}
