package io.github.rejatkrishnan.lodestar.dashboard;

import io.github.rejatkrishnan.lodestar.Drive;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.control.PathFollower;
import io.github.rejatkrishnan.lodestar.control.Tuning;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.hardware.Logs;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.localization.TagSighting;
import io.github.rejatkrishnan.lodestar.mechanism.Mechanism;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.season.FieldDrawing;
import io.github.rejatkrishnan.lodestar.season.Game;
import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Map;
import java.util.Properties;
import java.util.concurrent.ConcurrentLinkedQueue;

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

    /** Lets the page start and stop OpModes. Only the simulator has one. On a robot that is the Driver Station's job. */
    public interface Runner {
        List<String> opModes();

        void init(String opMode);

        void start();

        void stop();

        /** Other buttons for the page, such as pushing the robot. */
        List<String> tricks();

        void trick(String name);

        /** Keys held on the page, for driver control. */
        void keys(String held);

        /** The files with the robot's code, for the path maker, such as "autos/ClosedSideAuto.java". */
        default List<String> files() {
            return Collections.emptyList();
        }

        /** What is in one of these files, or null. */
        default String read(String file) {
            return null;
        }

        /**
         * Changes one of these files, but only if it still is as it was when it was read. Returns what to tell the page if that did not
         * work, and null if it did.
         */
        default String write(String file, String before, String after) {
            return "This simulator cannot save. Copy the code instead.";
        }

        /** What is wrong with the code since it was changed, such as "Robot.java, line 12: ';' expected". */
        default List<String> mistakes() {
            return Collections.emptyList();
        }

        /** The robot that the code in a file is for, or null. It is not connected to anything. */
        default LodestarRobot robot(String file) {
            return null;
        }

        /** What tuning that robot gives in the simulator, or null. */
        default RobotCalibration calibration(LodestarRobot robot) {
            return null;
        }
    }

    private static final double INTERVAL = 0.05;
    private static final String OTHER_VERSION = "This page is older or newer than the program behind it. Load it again.";

    private static final Hub hub = new Hub();
    private static Server server;
    private static volatile Runner runner;
    private static volatile String opMode = "";
    private static List<String> lines = Collections.emptyList(); // what the OpMode shows on the Driver Station
    private static volatile Logs logs;

    // The robot being shown, and what can be changed on it. Only the robot's own thread touches these.
    private static volatile LodestarRobot robot;
    private static Panel panel = Panel.empty();
    private static double nextSend;
    private static Path shownPath;
    private static int shownPlans = -1;
    private static final ConcurrentLinkedQueue<String[]> inbox = new ConcurrentLinkedQueue<>();

    private Dashboard() {}

    // ---- Called by the robot ---------------------------------------------------------------------------

    /** Starts showing a robot. */
    public static void attach(LodestarRobot shown) {
        robot = shown;
        logs = shown.hardware().logs();
        inbox.clear();
        shownPath = null;
        shownPlans = -1;
        nextSend = 0;
        lines = Collections.emptyList();
        panel = Panel.empty();
        addTuning(shown.tuning());
        for (Object owner : shown.liveOwners()) addLive(owner);
        for (Mechanism m : shown.mechanisms()) m.doPanel(panel.in(m.name()));
        applySaved(shown.hardware().loadValues());
        startServer(shown.hardware().isSimulated());
        hub.publishInfo(describe());
        hub.publish("path", "[]");
        hub.publish("plans", "[]");
    }

    /** Applies what was changed on the page. */
    public static void beforeCommands(LodestarRobot shown) {
        if (shown != robot || inbox.isEmpty()) return;
        String[] message;
        while ((message = inbox.poll()) != null) handle(message);
        hub.publishInfo(describe());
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

    /** The OpMode has ended. */
    public static void detach(LodestarRobot shown) {
        if (shown != robot) return;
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
        startServer(true);
        hub.publishInfo(describe());
        return server != null;
    }

    private static synchronized void startServer(boolean thisComputerOnly) {
        if (server != null) return;
        try {
            server = new Server(PORT, thisComputerOnly, hub, new Server.Receiver() {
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
    private static String receive(String action, String name, String value) {
        if (runner != null) {
            switch (action) {
                case "init": runner.init(name); return null;
                case "start": runner.start(); return null;
                case "stop": runner.stop(); return null;
                case "trick": runner.trick(name); return null;
                case "keys": runner.keys(name); return null;
                default: break;
            }
        }
        LodestarRobot r = robot;
        if (r == null) return "No OpMode is running.";
        if ((action.equals("run") || action.equals("move")) && !r.isStarted()) return "Press START first.";
        inbox.add(new String[] {action, name, value});
        return null;
    }

    /** Answers the path maker. Runs on a server thread, too. */
    private static String paths(String what, Map<String, String> form) throws Server.Refused {
        Runner r = runner;
        String file = form.getOrDefault("file", "");
        switch (what) {
            case "look":
                try {
                    return PathMaker.look(form.getOrDefault("code", ""), file, robot, r);
                } catch (RuntimeException | StackOverflowError e) {
                    throw new Server.Refused("This page could not read the code: " + e);
                }
            case "files":
                List<String> files = new ArrayList<>();
                if (r != null) for (String each : r.files()) if (PathMaker.hasPaths(r.read(each))) files.add(each);
                return list(files);
            case "read":
                String code = r == null ? null : r.read(file);
                if (code == null) throw new Server.Refused("There is no file " + file + " any more.");
                return code;
            case "write":
                String problem = r == null ? "Only the simulator can save." : r.write(file, form.get("before"), form.get("code"));
                if (problem != null) throw new Server.Refused(problem);
                return list(r.mistakes());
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
        LodestarRobot shown = robot;
        if (shown == null && runner != null) shown = runner.robot("");
        return shown == null ? null : shown.game();
    }

    private static String list(List<String> texts) {
        Json j = new Json().openList();
        for (String each : texts) j.text(each);
        return j.closeList().toString();
    }

    private static void handle(String[] message) {
        String action = message[0], name = message[1];
        switch (action) {
            case "set":
            case "move":
                Panel.Value v = find(name);
                if (v == null) return;
                try {
                    double number = Double.parseDouble(message[2]);
                    if (!Double.isNaN(number) && !Double.isInfinite(number)) {
                        v.set.accept(Math.max(v.low, Math.min(v.high, number)));
                    }
                } catch (NumberFormatException ignored) {
                    // Not a number, so keep the old value.
                }
                return;
            case "reset":
                for (Panel.Value each : panel.values) {
                    if (!each.moves && (name.isEmpty() || each.key().equals(name))) each.set.accept(each.inCode);
                }
                return;
            case "save":
                Properties changed = new Properties();
                for (Panel.Value each : panel.values) {
                    if (!each.moves && each.changed()) {
                        changed.setProperty(each.key(), Double.toString(each.get.getAsDouble()));
                    }
                }
                robot.hardware().saveValues(changed);
                return;
            case "run":
                for (Panel.Action a : panel.actions) {
                    if (a.key().equals(name)) robot.run(a.command.get());
                }
                return;
            default:
        }
    }

    private static Panel.Value find(String key) {
        for (Panel.Value v : panel.values) if (v.key().equals(key)) return v;
        return null;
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

    private static void applySaved(Properties saved) {
        if (saved == null) return;
        for (String key : saved.stringPropertyNames()) {
            Panel.Value v = find(key);
            if (v == null) continue; // it was renamed or removed from the code
            try {
                v.set.accept(Math.max(v.low, Math.min(v.high, Double.parseDouble(saved.getProperty(key)))));
            } catch (NumberFormatException ignored) {
                // Damaged line. The number in the code still applies.
            }
        }
    }

    /** How many numbers differ from the code because of the dashboard. */
    public static int changedValues() {
        int n = 0;
        for (Panel.Value v : panel.values) if (!v.moves && v.changed()) n++;
        return n;
    }

    // ---- What the page is told ---------------------------------------------------------------------------

    private static String describe() {
        Json j = new Json().open();
        LodestarRobot r = robot;
        j.key("simulator").flag(runner != null);
        if (runner != null) {
            j.key("opModes").openList();
            for (String s : runner.opModes()) j.text(s);
            j.closeList().key("tricks").openList();
            for (String s : runner.tricks()) j.text(s);
            j.closeList().key("mistakes").openList();
            for (String s : runner.mistakes()) j.text(s);
            j.closeList();
        }
        if (r != null) {
            j.key("robot").open().key("length").number(r.length()).key("width").number(r.width());
            j.key("odometry").text(r.odometryKind()).key("tuned").flag(r.calibration().tuned);
            j.key("calibration").text(r.calibration().tuned ? r.calibration().toText() : "").close();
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
                j.key("low").number(v.low).key("high").number(v.high).key("now").number(v.get.getAsDouble());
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
        j.key("game").text(game.name()).key("field").openList();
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
        if (f.mode() != PathFollower.Mode.IDLE) {
            Pose g = f.target();
            j.key("target").openList().number(g.x).number(g.y).number(g.heading).closeList();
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
