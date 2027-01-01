package io.github.rejatkrishnan.lodestar.dashboard;

import io.github.rejatkrishnan.lodestar.Drive;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.Words;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.control.PathFollower;
import io.github.rejatkrishnan.lodestar.control.Tuning;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.hardware.Background;
import io.github.rejatkrishnan.lodestar.hardware.CodeFiles;
import io.github.rejatkrishnan.lodestar.hardware.Logs;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.hardware.Storage;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.localization.TagSighting;
import io.github.rejatkrishnan.lodestar.mechanism.Mechanism;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.plan.SeenBall;
import io.github.rejatkrishnan.lodestar.plan.Solid;
import io.github.rejatkrishnan.lodestar.plan.Traffic;
import io.github.rejatkrishnan.lodestar.season.FieldDrawing;
import io.github.rejatkrishnan.lodestar.season.Game;
import java.io.File;
import java.lang.reflect.Field;
import java.util.Collections;
import java.util.List;
import java.util.Map;
import java.util.Properties;
import java.util.concurrent.ConcurrentLinkedQueue;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import java.util.function.Consumer;

/**
 * A web page that shows the robot live and changes its numbers while it runs. Two more pages draw paths and show the last runs.
 *
 * <p>Connect a laptop to the robot's Wi-Fi and open {@code http://192.168.43.1:8888}. With the simulator,
 * open {@code http://localhost:8888}. It starts by itself, and costs the robot nothing while no page is
 * open. Changes made on the page wait in a queue and are applied between loops, so they can never catch
 * the code half way through a calculation.
 */
public final class Dashboard {
    public static final int PORT = 8888;

    /** Where the pages of a robot are, for a laptop on its Wi-Fi. */
    public static final String ADDRESS = "http://192.168.43.1:" + PORT;

    /** Lets the page start and stop OpModes. Only the simulator has one. On a robot that is the Driver Station's job. */
    public interface Runner extends CodeFiles {
        List<String> opModes();

        void init(String opMode);

        void start();

        void stop();

        /** Other buttons for the page, such as pushing the robot. */
        List<String> tricks();

        void trick(String name);

        /** Keys held on the page, for driver control. */
        void keys(String held);

        /** The robot that the code in a file is for, or null. It is not connected to anything. */
        default LodestarRobot robot(String file) {
            return null;
        }

        /** What tuning that robot gives in the simulator, or null. */
        default RobotCalibration calibration(LodestarRobot robot) {
            return null;
        }

        /** What is wrong with the program that runs, or with the one that ran last. */
        default List<String> troubles() {
            return Collections.emptyList();
        }
    }

    /** Lets the page begin programs of a robot that then drive a simulated one, while the robot itself stands still. */
    public interface DryRuns {
        /** Looks which programs there are, because somebody has just opened the page. */
        void look();

        /** The programs that can do that. True stands for an autonomous. */
        Map<String, Boolean> programs();

        /** The one that does it right now, or null. */
        String now();

        boolean isStarted();

        /** What people should know about this dry run or the last one, or null. */
        String says();

        /** What was wrong with it. */
        List<String> troubles();

        /** Begins one, as INIT does. This and the next two return why that is not possible, or null. */
        String init(String program);

        String start();

        String stop();

        /** The page is still open. */
        void alive();
    }

    /** What somebody has done on the page. */
    private static final class Message {
        final String action, name, value;
        final CountDownLatch done = new CountDownLatch(1);

        // If somebody wants to save the numbers
        volatile Panel its;
        volatile Properties changed; // those that differ from the code

        Message(String action, String name, String value) {
            this.action = action;
            this.name = name;
            this.value = value;
        }
    }

    private static final double INTERVAL = 0.05;
    private static final int PATIENCE = 2; // seconds until a program should have looked at a message
    private static final String NOTHING_RUNS = "No OpMode is running.";
    private static final String OTHER_VERSION = "This page is older or newer than the program behind it. Load it again.";

    private static final Hub hub = new Hub();
    static volatile int port = PORT; // tests that run at the same time need different ones
    private static Server server;
    private static volatile Runner runner;
    private static volatile DryRuns dryRuns;
    private static volatile String opMode = "";
    private static volatile List<String> lines = Collections.emptyList(); // what the OpMode shows on the Driver Station
    private static volatile Logs logs;
    private static volatile CodeFiles code; // the team's code, if it is on the robot
    private static volatile boolean over; // the robot being shown has done its work

    private static volatile LodestarRobot known; // what the robot looks like, also before any program has run

    // The robot being shown, and what can be changed on it. Only the robot's own thread touches these until its work is over, and then whoever
    // holds the lock of the inbox.
    private static volatile LodestarRobot robot;
    private static Panel panel = Panel.empty();
    private static double nextSend;
    private static Path shownPath;
    private static int shownPlans = -1;
    private static final ConcurrentLinkedQueue<Message> inbox = new ConcurrentLinkedQueue<>();

    private Dashboard() {}

    // ---- Called by the robot ---------------------------------------------------------------------------

    /**
     * Opens the pages of a robot that has just been switched on. No program has run yet, but paths can be drawn, and the last runs are there. If
     * somebody has switched the pages off, this closes them instead.
     *
     * @param its what the robot looks like. It is not connected to anything
     */
    public static void open(LodestarRobot its, Storage storage) {
        if (!its.hasDashboard() || !storage.hasPages()) {
            close();
            return;
        }
        its.load(storage);
        synchronized (inbox) {
            if (robot == null || over) { // otherwise a program was quicker
                robot = null;
                panel = Panel.empty(); // the last program may have run with other code
                known = its;
                logs = storage.logs();
                code = storage.code();
                hub.publishInfo(describe());
                hub.publish("ended", "{}"); // nothing runs
            }
        }
        startServer(false, storage.uploads());
    }

    /** Closes the pages. Those that are open in a browser say so. */
    public static void close() {
        synchronized (Dashboard.class) {
            server = null;
        }
        hub.publish("off", "{}");
        Server.endAll();
        hub.publish("off", "{}"); // wakes up those that wait for something new, so that they end, too
    }

    /** From now on, the page can begin dry runs. */
    public static void offer(DryRuns runs) {
        dryRuns = runs;
    }

    /** Tells the page what is new about them. */
    public static void showDryRuns() {
        DryRuns runs = dryRuns;
        if (runs != null) hub.publish("dry", describe(runs));
    }

    /** Starts showing a robot. From now on, it has the numbers that somebody has saved on the dashboard, also while the pages are closed. */
    public static void attach(LodestarRobot shown) {
        RobotHardware hardware = shown.hardware();
        synchronized (inbox) {
            robot = known = shown;
            logs = hardware.logs();
            code = hardware.code();
            over = false;
            inbox.clear();
            shownPath = null;
            shownPlans = -1;
            nextSend = 0;
            lines = Collections.emptyList();
            panel = Panel.empty();
            addTuning(shown.tuning());
            for (Object owner : shown.liveOwners()) addLive(owner);
            for (Mechanism m : shown.mechanisms()) m.doPanel(panel.in(m.name()));
            panel.apply(hardware.loadValues());
        }
        // Competitions allow no pages on a robot's Wi-Fi. That says nothing against the simulator on a laptop.
        if (!hardware.isSimulated() && !(shown.hasDashboard() && hardware.hasPages())) {
            close();
            return;
        }
        startServer(hardware.isSimulated(), hardware.uploads());
        hub.forget("state"); // that was another program's
        hub.publishInfo(describe());
        hub.publish("path", "[]");
        hub.publish("plans", "[]");
    }

    /** Applies what was changed on the page. */
    public static void beforeCommands(LodestarRobot shown) {
        if (shown != robot || inbox.isEmpty()) return;
        handleAll();
        hub.publishInfo(describe());
    }

    private static void handleAll() {
        for (Message each = inbox.poll(); each != null; each = inbox.poll()) handle(each);
    }

    /** Sends the page a new picture, if one is due and somebody is watching. */
    public static void afterLoop(LodestarRobot shown) {
        if (shown != robot || !hub.watched()) return;
        double now = shown.hardware().clock().seconds();
        if (now < nextSend && nextSend - now < 1) return;
        nextSend = now + INTERVAL;
        Drive drive = shown.drive;
        if (drive.plannedPaths().size() != shownPlans) {
            shownPlans = drive.plannedPaths().size();
            Json j = new Json().openList();
            for (Path p : drive.plannedPaths()) outline(j, p);
            hub.publish("plans", j.closeList().toString());
        }
        Path current = drive.follower().path();
        if (current != shownPath) {
            shownPath = current;
            Json j = new Json();
            if (current == null) j.openList().closeList();
            else outline(j, current);
            hub.publish("path", j.toString());
        }
        hub.publish("state", state(shown, now));
    }

    /**
     * Saves the numbers of one mechanism as they are now, just as the page does it for all of them. It doesn't make the robot wait for that.
     *
     * @param failed hears in words why they could not be saved, or null, from another thread
     */
    public static void save(LodestarRobot shown, String mechanism, Consumer<String> failed) {
        if (shown != robot) return;
        Panel its = panel;
        Properties changed = its.changed();
        Storage storage = shown.hardware();
        Background.run(() -> storage.changeValues(file -> its.write(changed, mechanism, file)), failed);
        hub.publishInfo(describe());
    }

    /** The OpMode has ended. */
    public static void detach(LodestarRobot shown) {
        synchronized (inbox) {
            if (shown != robot || over) return;
            over = true;
            panel.end();
            handleAll();
        }
        hub.publish("ended", "{}");
    }

    /** Names the OpMode on the page, and in the log of its run. */
    public static void showOpMode(String name) {
        opMode = name;
    }

    /** Shows the lines on the page that an OpMode writes on the Driver Station. */
    public static void showLines(List<String> newLines) {
        lines = newLines;
    }

    /** True while the page is open somewhere. */
    public static boolean isWatched() {
        return hub.watched();
    }

    /** What {@link #showOpMode} was told last. */
    public static String opMode() {
        return opMode;
    }

    /** Used by the simulator to put its controls on the page. Returns false when the port is taken. */
    public static boolean serveSimulator(Runner newRunner) {
        runner = newRunner;
        startServer(true, null);
        hub.publishInfo(describe());
        return server != null;
    }

    private static synchronized void startServer(boolean thisComputerOnly, File uploads) {
        if (server != null) return;
        hub.forget("off");
        try {
            server = new Server(port, thisComputerOnly, new Pages(uploads), hub, new Server.Receiver() {
                @Override
                public String receive(String action, String name, String value) {
                    return Dashboard.receive(action, name, value);
                }

                @Override
                public String paths(String what, Map<String, String> form) throws Server.Refused {
                    return Dashboard.paths(what, form);
                }

                @Override
                public String runs(String what, String name, String log) throws Server.Refused {
                    return Dashboard.runs(what, name, log);
                }
            });
        } catch (java.io.IOException e) {
            // A robot must run without its dashboard, for example when the port is taken.
            System.err.println("Lodestar: the dashboard could not start: " + e.getMessage());
        }
    }

    // ---- Messages from the page ------------------------------------------------------------------------

    /** Runs on a server thread. Returns what to tell the page, or null when all is well. */
    static String receive(String action, String name, String value) {
        DryRuns runs = dryRuns;
        if (runner != null) {
            switch (action) {
                case "init": runner.init(name); return null;
                case "start": runner.start(); return null;
                case "stop": runner.stop(); return null;
                case "trick": runner.trick(name); return null;
                case "keys": runner.keys(name); return null;
                case "look": return null;
                default: break;
            }
        } else if (runs != null) {
            switch (action) {
                case "init": return runs.init(name);
                case "start": return runs.start();
                case "stop": return runs.stop();
                case "look": runs.look(); return null;
                case "alive": runs.alive(); return null;
                default: break;
            }
        }
        if (action.equals("look") || action.equals("alive")) return null; // the page asks that by itself
        Message message = new Message(action, name, value);
        LodestarRobot its;
        synchronized (inbox) {
            its = robot;
            boolean moves = moves(action);
            if (its == null || over && moves) return NOTHING_RUNS;
            if (moves && !its.isStarted()) return "Press START first.";
            if (over) { // people often save their numbers only after STOP
                handle(message);
                hub.publishInfo(describe());
            } else {
                inbox.add(message);
            }
        }
        return action.equals("save") ? save(message, its.hardware()) : null;
    }

    private static boolean moves(String action) {
        return action.equals("run") || action.equals("move");
    }

    /** The program itself only says which numbers differ from the code. Writing a file would take too long for one of its loops. */
    private static String save(Message message, Storage storage) {
        try {
            if (!message.done.await(PATIENCE, TimeUnit.SECONDS)) return "Not saved, because the program is busy with something else. Try again.";
            storage.changeValues(file -> message.its.write(message.changed, null, file));
            return null;
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            return "Not saved.";
        } catch (RuntimeException e) {
            return e.getMessage();
        }
    }

    /** Answers the path maker. Runs on a server thread, too. */
    static String paths(String what, Map<String, String> form) throws Server.Refused {
        Runner r = runner;
        CodeFiles its = r != null ? r : code;
        String file = form.getOrDefault("file", "");
        switch (what) {
            case "look":
                try {
                    return PathMaker.look(form.getOrDefault("code", ""), file, known, r, its);
                } catch (RuntimeException | StackOverflowError e) {
                    throw new Server.Refused("This page could not read the code: " + e);
                }
            case "pedro":
                try {
                    return PedroFile.read(form.getOrDefault("text", ""), form.getOrDefault("name", ""), form.getOrDefault("code", ""));
                } catch (IllegalArgumentException e) {
                    throw new Server.Refused(e.getMessage());
                } catch (RuntimeException e) {
                    throw new Server.Refused("This page could not read the file: " + e);
                }
            case "files":
                String drawn = its == null ? null : its.drawnPaths();
                Json j = new Json().open().key("onRobot").flag(r == null).key("drawn").text(drawn == null ? "" : drawn).key("files").openList();
                if (its != null) for (String each : its.files()) if (each.equals(drawn) || PathMaker.hasPaths(its.read(each))) j.text(each);
                return j.closeList().close().toString();
            case "read":
                String now = its == null ? null : its.read(file);
                if (now == null) throw new Server.Refused("There is no file " + file + " any more.");
                return now;
            case "write":
                LodestarRobot shown = robot;
                // Building the code keeps the robot's computer busy for a while. Drawn paths need no building.
                boolean drives = r == null && shown != null && shown.isStarted() && !over && !file.equals(its == null ? null : its.drawnPaths());
                String problem = its == null ? "Only the simulator can save."
                        : drives ? "Press STOP on the Driver Station first, then save again."
                        : its.write(file, form.get("before"), form.get("code"));
                if (problem != null) throw new Server.Refused(problem);
                return "";
            case "build":
                return list(its == null ? Collections.<String>emptyList() : its.mistakes());
            default:
                throw new Server.Refused(OTHER_VERSION);
        }
    }

    /** Answers the page about the last runs, on a server thread as well. */
    private static String runs(String what, String name, String log) throws Server.Refused {
        try {
            switch (what) {
                case "list":
                    return list(RunPage.names(logs));
                case "read":
                    return RunPage.read(logs, name);
                case "look":
                    return RunPage.look(RunPage.read(logs, name), game());
                case "open":
                    return RunPage.look(log, game());
                default:
                    throw new Server.Refused(OTHER_VERSION);
            }
        } catch (RuntimeException e) {
            throw new Server.Refused("This page could not read the log: " + e);
        }
    }

    /** What stands on the field that the robot drives on, or null if nobody knows. */
    private static Game game() {
        LodestarRobot shown = known;
        if (shown == null && runner != null) shown = runner.robot("");
        return shown == null ? null : shown.game();
    }

    private static String list(List<String> texts) {
        Json j = new Json().openList();
        for (String each : texts) j.text(each);
        return j.closeList().toString();
    }

    private static void handle(Message message) {
        if (over && moves(message.action)) return;
        switch (message.action) {
            case "set":
            case "move":
                panel.set(message.name, message.value);
                break;
            case "reset":
                panel.reset(message.name);
                break;
            case "save":
                message.its = panel;
                message.changed = panel.changed();
                break;
            case "run":
                for (Panel.Action a : panel.actions) {
                    if (a.key().equals(message.name)) robot.run(a.command.get());
                }
                break;
            default:
        }
        message.done.countDown();
    }

    // ---- What can be changed ---------------------------------------------------------------------------

    private static void addTuning(Tuning t) {
        panel.in("Driving")
                .number("Responsiveness", "Lower it if the robot shakes, raise it if it corrects slowly",
                        0.4, 2, () -> t.responsiveness, v -> t.responsiveness = v)
                .number("Grip", "Lower it if the wheels slip or the robot slides past the end",
                        0.3, 1, () -> t.grip, v -> t.grip = v)
                .number("Acceleration limit", "In/s^2. Lower it if the robot still lifts its wheels. At 400, only what Auto Tune"
                        + " found counts",
                        60, 400, () -> t.maxAcceleration, v -> t.maxAcceleration = v)
                .number("Position tolerance", "Inches from the end that count as arrived",
                        0.1, 4, () -> t.positionTolerance, v -> t.positionTolerance = v)
                .number("Heading tolerance", "Degrees from the end that count as arrived",
                        0.2, 10, () -> t.headingTolerance, v -> t.headingTolerance = v)
                .number("Settle time", "Longest wait at the end of a path, in seconds",
                        0, 3, () -> t.settleTimeout, v -> t.settleTimeout = v);
    }

    /** Finds the fields marked {@link Live}. */
    private static void addLive(Object owner) {
        for (Class<?> c = owner.getClass(); c != null && c != Object.class; c = c.getSuperclass()) {
            for (Field f : c.getDeclaredFields()) {
                Live live = f.getAnnotation(Live.class);
                if (live == null) continue;
                f.setAccessible(true);
                Class<?> type = f.getType();
                if (type != double.class && type != int.class && type != boolean.class) {
                    throw new IllegalStateException("@Live works on double, int and boolean, and \"" + f.getName()
                            + "\" is " + type.getSimpleName());
                }
                double now = read(f, owner);
                double low = live.min(), high = live.max();
                if (type == boolean.class) {
                    low = 0;
                    high = 1;
                }
                if (Double.isNaN(low)) low = now < 0 ? now * 3 : 0;
                if (Double.isNaN(high)) high = now > 0 ? now * 3 : 1;
                panel.in("My values").number(f.getName(), live.note(), low, high,
                        () -> read(f, owner), v -> write(f, owner, v));
            }
        }
    }

    private static double read(Field f, Object owner) {
        try {
            if (f.getType() == boolean.class) return f.getBoolean(owner) ? 1 : 0;
            return f.getType() == int.class ? f.getInt(owner) : f.getDouble(owner);
        } catch (IllegalAccessException e) {
            throw new IllegalStateException(e);
        }
    }

    private static void write(Field f, Object owner, double value) {
        try {
            if (f.getType() == boolean.class) f.setBoolean(owner, value >= 0.5);
            else if (f.getType() == int.class) f.setInt(owner, (int) Math.round(value));
            else f.setDouble(owner, value);
        } catch (IllegalAccessException e) {
            throw new IllegalStateException("@Live fields cannot be final: " + f.getName(), e);
        }
    }

    /** How many numbers differ from the code because of the dashboard. */
    public static int changedValues() {
        return panel.changed().size();
    }

    // ---- What the page is told ---------------------------------------------------------------------------

    static String describe(DryRuns runs) {
        Json j = new Json().open().key("programs").openList();
        for (Map.Entry<String, Boolean> each : runs.programs().entrySet()) {
            j.open().key("name").text(each.getKey()).key("auto").flag(each.getValue()).close();
        }
        j.closeList().key("now").text(runs.now() == null ? "" : runs.now()).key("started").flag(runs.isStarted());
        j.key("says").text(runs.says() == null ? "" : runs.says()).key("troubles").openList();
        for (String each : runs.troubles()) j.text(each);
        return j.closeList().close().toString();
    }

    static String describe() {
        Json j = new Json().open();
        LodestarRobot r = known;
        j.key("simulator").flag(runner != null);
        if (runner != null) {
            j.key("opModes").openList();
            for (String s : runner.opModes()) j.text(s);
            j.closeList().key("tricks").openList();
            for (String s : runner.tricks()) j.text(s);
            j.closeList().key("mistakes").openList();
            for (String s : runner.mistakes()) j.text(s);
            j.closeList().key("troubles").openList();
            for (String s : runner.troubles()) j.text(s);
            j.closeList();
        }
        if (r != null) {
            j.key("robot").open().key("length").number(r.length()).key("width").number(r.width());
            j.key("odometry").text(r.odometryKind()).key("tuned").flag(r.calibration().tuned);
            j.key("calibration").text(r.calibration().tuned ? Words.code(r.calibration().toText(), "") : "").close(); // it is for Robot.java
            describeField(j, r.game());
            j.key("tags").openList();
            for (Map.Entry<Integer, TagMap.Landmark> e : r.map().tagsById().entrySet()) {
                j.open().key("id").text(e.getValue().key).key("places").openList();
                for (double[] p : e.getValue().places()) j.openList().number(p[0]).number(p[1]).closeList();
                j.closeList().close();
            }
            j.closeList();
            j.key("values").openList();
            for (Panel.Value v : panel.values) {
                j.open().key("group").text(v.group).key("name").text(v.name).key("note").text(v.note);
                j.key("low").number(v.low).key("high").number(v.high).key("now").number(v.now());
                j.key("code").number(v.inCode).key("moves").flag(v.moves).close();
            }
            j.closeList().key("actions").openList();
            for (Panel.Action a : panel.actions) j.open().key("group").text(a.group).key("name").text(a.name).close();
            j.closeList();
        }
        return j.close().toString();
    }

    /** The game's name and the picture of its field. */
    static void describeField(Json j, Game game) {
        if (game == null) return;
        FieldDrawing drawing = new FieldDrawing();
        game.draw(drawing);
        j.key("game").text(game.name()).key("field");
        shapes(j, drawing);
    }

    private static void shapes(Json j, FieldDrawing drawing) {
        j.openList();
        for (FieldDrawing.Shape s : drawing.shapes()) {
            j.open().key("kind").text(s.kind).key("color").text(s.color).key("text").text(s.text).key("at").openList();
            for (double n : s.numbers) j.number(n);
            j.closeList().close();
        }
        j.closeList();
    }

    private static void outline(Json j, Path p) {
        int n = (int) Math.max(8, Math.min(80, p.length() / 1.5));
        j.openList();
        for (int i = 0; i <= n; i++) {
            Pose at = p.poseAt(i / (double) n);
            j.number(at.x).number(at.y).number(at.heading);
        }
        j.closeList();
    }

    private static String state(LodestarRobot r, double now) {
        Drive d = r.drive;
        PathFollower f = d.follower();
        Pose p = d.pose();
        Twist v = d.velocity();
        Json j = new Json().open();
        j.key("t").number(now).key("opMode").text(opMode).key("stage").text(r.stage());
        j.key("pose").openList().number(p.x).number(p.y).number(p.heading).closeList();
        Pose truth = r.hardware().truePose();
        if (truth != null) j.key("truth").openList().number(truth.x).number(truth.y).number(truth.heading).closeList();
        List<Pose> crowd = r.hardware().trueOthers();
        if (!crowd.isEmpty()) {
            j.key("crowd").openList();
            for (Pose o : crowd) j.openList().number(o.x).number(o.y).number(o.heading).closeList();
            j.closeList();
        }
        List<Traffic.Other> others = r.traffic().others(); // those that its cameras see
        if (!others.isEmpty()) {
            j.key("others").openList();
            for (Traffic.Other o : others) j.openList().number(o.x).number(o.y).number(o.vx).number(o.vy).closeList();
            j.closeList();
        }
        List<Solid> loose = r.hardware().trueBalls();
        if (!loose.isEmpty()) {
            j.key("loose").openList();
            for (Solid b : loose) if (b.kind != null) j.openList().number(b.x).number(b.y).number(b.kind.thick).number(b.kind.color).closeList();
            j.closeList();
        }
        List<SeenBall> balls = r.traffic().ballsSoFar(); // those that they know of
        if (!balls.isEmpty()) {
            j.key("balls").openList();
            for (SeenBall b : balls) j.openList().number(b.x).number(b.y).number(b.kind.thick).number(b.kind.color).closeList();
            j.closeList();
        }
        if (f.mode() != PathFollower.Mode.IDLE) {
            Pose g = f.target();
            j.key("target").openList().number(g.x).number(g.y).number(g.heading).closeList();
        }
        List<Obstacle> avoided = d.avoided();
        if (!avoided.isEmpty()) {
            FieldDrawing drawing = new FieldDrawing();
            for (Obstacle o : avoided) {
                drawing.obstacle("gray", o).text("ink", o.x, o.y, o.name);
            }
            shapes(j.key("avoids"), drawing);
        }
        j.key("mode").text(f.mode().name());
        j.key("speed").number(v.speed()).key("turn").number(Math.toDegrees(v.omega));
        j.key("wanted").number(f.mode() == PathFollower.Mode.PATH ? f.targetSpeed() : 0);
        j.key("off").number(f.mode() == PathFollower.Mode.IDLE ? 0 : f.positionError());
        j.key("offTurn").number(f.mode() == PathFollower.Mode.IDLE ? 0 : f.headingErrorDegrees());
        j.key("volts").number(d.voltage()).key("rate").number(r.loopRate()).key("slowest").number(r.slowestLoopMillis());
        j.key("powers").openList();
        for (double each : d.lastPowers()) j.number(each);
        j.closeList();
        j.key("problems").openList();
        for (String each : r.problems()) j.text(each);
        j.closeList();
        if (!d.cameras().isEmpty()) {
            j.key("lost").flag(d.isLost());
            j.key("sure").number(d.localization().positionUncertainty());
            j.key("used").number(d.localization().accepted()).key("ignored").number(d.localization().rejected());
            j.key("seen").openList();
            for (TagSighting t : d.recentSightings()) j.text(t.landmark.key);
            j.closeList();
        }
        j.key("lines").openList();
        for (String each : lines) j.text(each);
        j.closeList();
        j.key("running").openList();
        List<Command> running = r.scheduler().running();
        for (int i = 0; i < running.size(); i++) j.text(running.get(i).toString());
        j.closeList();
        j.key("parts").openList();
        for (Mechanism m : r.mechanisms()) {
            View view = new View();
            m.doView(view);
            j.open().key("name").text(m.name()).key("kind").text(view.kind).key("value").number(view.value);
            j.key("goal").number(view.goal).key("low").number(view.low).key("high").number(view.high);
            j.key("power").number(view.power).key("ready").flag(view.ready).key("text").text(view.text).close();
        }
        j.closeList();
        return j.close().toString();
    }
}
