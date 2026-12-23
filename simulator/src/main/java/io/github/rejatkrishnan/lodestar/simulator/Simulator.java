package io.github.rejatkrishnan.lodestar.simulator;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.dashboard.Dashboard;
import io.github.rejatkrishnan.lodestar.ftc.LodestarAuto;
import io.github.rejatkrishnan.lodestar.ftc.LodestarOpMode;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.mechanism.Mechanism;
import io.github.rejatkrishnan.lodestar.mechanism.PositionMotor;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.tuning.AutoTuner;
import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;
import java.util.concurrent.ConcurrentLinkedQueue;

/**
 * Runs TeamCode's OpModes on this computer. It drives a simulated robot with real motor, battery, wheel
 * slip and camera behavior, and shows it on the dashboard.
 */
public final class Simulator implements Dashboard.Runner {
    private static final double LOOP = 0.010;

    /** How long an autonomous may take, in seconds. */
    private static final double AUTONOMOUS = 30;

    /** So many files that did not compile are listed. */
    private static final int MOST_SHOWN = 12;

    private final Map<String, Class<? extends LodestarOpMode>> opModes = new TreeMap<>();
    private final Map<Class<?>, RobotCalibration> tuned = new HashMap<>();
    private final ConcurrentLinkedQueue<Runnable> todo = new ConcurrentLinkedQueue<>();

    private LodestarOpMode opMode;
    private SimHardware hardware;
    private boolean started, redTipped, withPage = true;
    private double startedAt;
    private volatile String keys = "";

    /** @param args the folders with compiled robot code, and "autos" in front to only try every autonomous once */
    public static void main(String[] args) throws Exception {
        boolean onlyAutos = args[0].equals("autos");
        String[] folders = onlyAutos ? Arrays.copyOfRange(args, 1, args.length) : args;
        Simulator s = new Simulator();
        for (String f : folders) s.find(new File(f), "");
        System.out.println();
        for (String f : folders) sayWhatIsMissing(new File(f, "left-out.txt"));
        if (s.opModes.isEmpty()) {
            System.err.println("No OpMode that extends LodestarAuto or LodestarTeleOp was found in "
                    + Arrays.toString(folders));
            System.exit(1);
        }
        if (onlyAutos) System.exit(s.tryAutos() ? 0 : 1);
        if (!Dashboard.serveSimulator(s)) {
            System.err.println("Is the simulator already running in another window? Stop that one first.");
            System.exit(1);
        }
        System.out.println("The simulator is running. Open http://localhost:" + Dashboard.PORT + " in a browser.");
        System.out.println("OpModes: " + s.opModes.keySet());
        System.out.println("Press Ctrl+C to stop.");
        s.runForever();
    }

    /** Shows the files that did not compile, so that nobody wonders where an OpMode is. */
    private static void sayWhatIsMissing(File list) throws IOException {
        if (list.length() == 0) return;
        List<String> lines = Files.readAllLines(list.toPath(), StandardCharsets.UTF_8);
        System.out.println("These files are not in the simulator, because they could not be compiled for this computer:");
        for (int i = 0; i < Math.min(MOST_SHOWN, lines.size()); i++) System.out.println("  " + lines.get(i));
        if (lines.size() > MOST_SHOWN) System.out.println("  and " + (lines.size() - MOST_SHOWN) + " more");
        System.out.println();
    }

    /** Looks for OpModes among the compiled classes. */
    private void find(File folder, String inPackage) {
        File[] files = folder.listFiles();
        if (files == null) return;
        for (File f : files) {
            if (f.isDirectory()) {
                find(f, inPackage + f.getName() + ".");
            } else if (f.getName().endsWith(".class")) {
                String name = inPackage + f.getName().substring(0, f.getName().length() - 6);
                try {
                    Class<?> c = Class.forName(name, false, getClass().getClassLoader());
                    if (!LodestarOpMode.class.isAssignableFrom(c)) continue;
                    Autonomous auto = c.getAnnotation(Autonomous.class);
                    TeleOp teleOp = c.getAnnotation(TeleOp.class);
                    if (auto == null && teleOp == null) continue;
                    String shown = auto != null ? auto.name() : teleOp.name();
                    opModes.put(shown.isEmpty() ? c.getSimpleName() : shown, c.asSubclass(LodestarOpMode.class));
                } catch (ClassNotFoundException | LinkageError e) {
                    // A class that needs a real robot. It cannot be simulated, so leave it out.
                }
            }
        }
    }

    // ---- Buttons on the page. They run on another thread, so they only leave a note. ----------------------

    @Override
    public List<String> opModes() {
        return new ArrayList<>(opModes.keySet());
    }

    @Override
    public void init(String name) {
        todo.add(() -> begin(name));
    }

    @Override
    public void start() {
        todo.add(() -> {
            if (opMode == null || started) return;
            started = true;
            startedAt = hardware.sim.seconds();
            opMode.startPressed();
        });
    }

    @Override
    public void stop() {
        todo.add(this::end);
    }

    @Override
    public List<String> tricks() {
        return Arrays.asList("Push the robot", "Tip red HIVE");
    }

    @Override
    public void trick(String name) {
        todo.add(() -> {
            if (hardware == null) return;
            if (name.startsWith("Push")) {
                double way = Math.random() * 2 * Math.PI;
                hardware.sim.bump(45 * Math.cos(way), 45 * Math.sin(way), 2 * Math.random() - 1);
            } else if (hardware.field != null) {
                redTipped = !redTipped;
                Biobuzz.lean(hardware.field, redTipped, false);
            }
        });
    }

    @Override
    public void keys(String held) {
        keys = held;
    }

    // ---- Every autonomous once ------------------------------------------------------------------------------

    /** Runs them without the page, as quickly as this computer can. Returns false if one of them did not finish. */
    private boolean tryAutos() {
        withPage = false;
        boolean fine = true;
        List<String> results = new ArrayList<>();
        for (String name : opModes.keySet()) {
            if (!LodestarAuto.class.isAssignableFrom(opModes.get(name))) continue;
            String problem = tryOnce(name);
            Pose p = problem == null ? hardware.truePose() : null;
            results.add(String.format(Locale.US, "  %-28s ", name) + (problem != null ? problem : String.format(Locale.US,
                    "finished after %4.1f s at x %.1f, y %.1f, heading %.1f", hardware.sim.seconds() - startedAt, p.x, p.y,
                    p.headingDegrees())));
            fine &= problem == null;
            end();
        }
        System.out.println();
        for (String line : results) System.out.println(line);
        return fine;
    }

    /** Returns what went wrong, or null. */
    private String tryOnce(String name) {
        begin(name);
        if (opMode == null) return "DID NOT START. The reason is above.";
        LodestarAuto auto = (LodestarAuto) opMode;
        try {
            for (int i = 0; i < 1000 && !auto.tickBeforeStart(); i++) hardware.advance(LOOP);
            auto.startPressed();
            startedAt = hardware.sim.seconds();
            do {
                auto.tick();
                hardware.advance(LOOP);
                if (hardware.sim.seconds() - startedAt > AUTONOMOUS) {
                    return "NOT FINISHED after 30 seconds. Still running: " + auto.robot().scheduler().running();
                }
            } while (!auto.isFinished());
            return null;
        } catch (RuntimeException e) {
            e.printStackTrace();
            return "STOPPED WITH AN ERROR. It is above.";
        }
    }

    // ---- Running -------------------------------------------------------------------------------------------

    private void begin(String name) {
        end();
        Class<? extends LodestarOpMode> type = opModes.get(name);
        if (type == null) return;
        try {
            opMode = type.getDeclaredConstructor().newInstance();
            opMode.gamepad1 = new Gamepad();
            opMode.gamepad2 = new Gamepad();
            LodestarRobot robot = opMode.robot();
            hardware = new SimHardware(new SimConfig(), 1);
            hardware.sim.walls(70.5, robot.length(), robot.width());
            hardware.saveCalibration(calibrationFor(robot));
            robot.showLive(opMode);
            Dashboard.showOpMode(name);
            if (!withPage) robot.hideDashboard();
            robot.connect(hardware);
            for (Mechanism m : robot.mechanisms()) {
                if (m instanceof PositionMotor) ((PositionMotor) m).guessNumbers();
            }
            hardware.matchMechanisms(robot);
            redTipped = false;
            if (hardware.field != null && robot.game() instanceof Biobuzz) Biobuzz.lean(hardware.field, false, false);
            opMode.prepare();
            Pose p = robot.pose();
            double side = p.heading < 0 ? -1 : 1;
            // A robot that has to find out where it is may stand anywhere, for example in front of its driver.
            hardware.place(robot.drive.isLost() ? new Pose(48 * side, -36 * side, p.heading) : p);
            started = false;
        } catch (ReflectiveOperationException | RuntimeException e) {
            e.printStackTrace();
            opMode = null;
        }
    }

    /** Tunes the simulated robot the first time, exactly as a real one is tuned. */
    private RobotCalibration calibrationFor(LodestarRobot robot) throws ReflectiveOperationException {
        RobotCalibration known = tuned.get(robot.getClass());
        if (known != null) return known;
        System.out.println("Tuning the simulated " + robot.getClass().getSimpleName() + "...");
        SimHardware workshop = new SimHardware(new SimConfig(), 1);
        LodestarRobot subject = robot.getClass().getDeclaredConstructor().newInstance();
        subject.hideDashboard();
        subject.connect(workshop);
        AutoTuner tuner = new AutoTuner(subject);
        while (!tuner.step()) workshop.advance(LOOP);
        subject.close();
        for (String line : tuner.summary()) System.out.println("  " + line);
        if (tuner.result() == null) throw new IllegalStateException(tuner.problem());
        tuned.put(robot.getClass(), tuner.result());
        return tuner.result();
    }

    private void end() {
        if (opMode != null) opMode.robot().close();
        opMode = null;
    }

    private void readKeys(Gamepad g) {
        String[] p = keys.split(" ");
        if (p.length < 9) return;
        g.left_stick_x = Float.parseFloat(p[0]);
        g.left_stick_y = Float.parseFloat(p[1]);
        g.right_stick_x = Float.parseFloat(p[2]);
        g.a = !p[3].equals("0");
        g.b = !p[4].equals("0");
        g.x = !p[5].equals("0");
        g.y = !p[6].equals("0");
        g.left_bumper = !p[7].equals("0");
        g.right_bumper = !p[8].equals("0");
    }

    private void runForever() throws InterruptedException {
        long next = System.nanoTime();
        while (true) {
            Runnable r;
            while ((r = todo.poll()) != null) r.run();
            if (opMode != null) {
                try {
                    readKeys(opMode.gamepad1);
                    if (started) opMode.tick();
                    else opMode.tickBeforeStart();
                    hardware.advance(LOOP);
                    if (started && opMode instanceof LodestarAuto && hardware.sim.seconds() - startedAt > AUTONOMOUS) end();
                } catch (RuntimeException e) {
                    e.printStackTrace();
                    end();
                }
            }
            next += (long) (LOOP * 1e9);
            long wait = next - System.nanoTime();
            if (wait > 0) Thread.sleep(wait / 1000000, (int) (wait % 1000000));
            else next = System.nanoTime();
        }
    }
}
