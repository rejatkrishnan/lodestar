package io.github.rejatkrishnan.lodestar;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Scheduler;
import io.github.rejatkrishnan.lodestar.control.PathFollower;
import io.github.rejatkrishnan.lodestar.dashboard.LastRun;
import io.github.rejatkrishnan.lodestar.dashboard.View;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.hardware.Csv;
import io.github.rejatkrishnan.lodestar.hardware.Logs;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.TagCamera;
import io.github.rejatkrishnan.lodestar.mechanism.Mechanism;
import io.github.rejatkrishnan.lodestar.mechanism.Positions;
import io.github.rejatkrishnan.lodestar.season.Game;
import java.io.IOException;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Iterator;
import java.util.List;
import java.util.Locale;

/**
 * Remembers the last few minutes, loop by loop: where the robot was and where it should have been, what its motors and mechanisms did,
 * and every command, path and warning. It is saved when the program ends, and the page at /runs shows it.
 */
final class RunLog implements Scheduler.Watcher, Logs.Table {
    private static final String DRIVING = "seconds,x,y,heading,forwardSpeed,leftSpeed,turnSpeed,mode,"
            + "targetX,targetY,targetHeading,positionError,headingError,distanceLeft,targetSpeed,pathSeconds,floorGrip,twist,"
            + "reactionMs,responsiveness,"
            + "frontLeft,frontRight,backLeft,backRight,volts,batteryOhms,"
            + "odometryRead,gyroError,motorDead,motorAsked,amps,sensorsMs,commandsMs,mechanismsMs,motorsMs";
    private static final String CAMERAS = ",tagsInView,tagsUsed,sureToInches";
    private static final String TRUTH = ",realX,realY,realHeading";

    /** The only one of these columns that holds text. It comes after all numbers. */
    private static final String SEEN = ",tagsSeen";

    /** So many events at most. */
    private static final int NOTES = 4000;

    /** Before START nothing moves, so a row now and then is enough. In seconds. */
    private static final double WHILE_WAITING = 0.05;

    /** So many commands may begin or end in a burst, and so many each second in the long run. The rest is left out. */
    private static final double BURST = 80, STEADY = 25;

    /** The same for the buttons of the gamepads. Nobody presses more, but a broken one might. */
    private static final double PRESSES = 40, EACH_SECOND = 10;

    private final String opMode;
    private final Drive drive;
    private final RobotHardware hardware;
    private final Game game;
    private final List<Mechanism> mechanisms = new ArrayList<>();
    private final List<String> kinds = new ArrayList<>();
    private final List<WatchedServo> servos = new ArrayList<>();
    private final View view = new View();
    private final String header;
    private final int columns;
    private final boolean cameras, simulated;
    private final SeenTags seen; // null without a camera
    private final float[] data;
    private final int most; // rows that there is room for
    private int rows;
    private double began = Double.NaN, last = Double.NaN;

    /** Something that happened, and the row of the loop in which it did. */
    private static final class Note {
        final int row;
        final String lane, what;
        String verb;
        int again; // the last row in which the same thing happened again

        Note(int row, String verb, String lane, String what) {
            this.row = again = row;
            this.verb = verb;
            this.lane = lane;
            this.what = what;
        }

        boolean isAbout(String itsLane, String itsName) {
            return itsLane.equals(lane) && itsName.equals(what);
        }
    }

    private final ArrayDeque<Note> notes = new ArrayDeque<>();
    private double room = BURST, presses = PRESSES;
    private final List<String> unheard = new ArrayList<>(); // buttons that are pressed, and there was no room for that
    /** What runs now, if its beginning is in the log, and if there was no room for that. */
    private final List<Command> told = new ArrayList<>(), leftOut = new ArrayList<>();
    private boolean overflowed, ready, testing;
    private int placings, wallsTouched, newWays;

    /** The part of a loop that ended last, and how long the parts took. */
    private double partEnded;
    private final double[] parts = new double[4];
    private int part;

    /** Mechanisms that show a number on the dashboard are in the log, too, and so is what every servo is told. */
    RunLog(String opMode, LodestarRobot robot) {
        this.opMode = opMode;
        drive = robot.drive;
        hardware = robot.hardware();
        game = robot.game();
        cameras = !drive.cameras().isEmpty();
        simulated = hardware.truePose() != null;
        placings = drive.placings;
        StringBuilder names = new StringBuilder(DRIVING), sorts = new StringBuilder();
        if (cameras) names.append(CAMERAS);
        if (simulated) names.append(TRUTH);
        for (Mechanism m : robot.mechanisms()) {
            look(m);
            if (view.kind.equals("text")) continue;
            mechanisms.add(m);
            kinds.add(view.kind);
            String name = cell(m.name());
            sorts.append(sorts.length() == 0 ? "," : "; ").append(name).append(": ").append(view.kind);
            if (!view.kind.equals("roller")) names.append(',').append(name);
            if (moves(view.kind)) names.append(',').append(name).append(" goal");
            if (hasMotor(view.kind)) names.append(',').append(name).append(" power");
            if (moves(view.kind)) names.append(',').append(name).append(" ready");
        }
        for (WatchedServo s : robot.servos) {
            if (isShown(s, robot.servos)) continue;
            servos.add(s);
            String name = "servo " + cell(s.name);
            sorts.append(sorts.length() == 0 ? "," : "; ").append(name).append(": servo");
            names.append(',').append(name);
        }
        columns = names.toString().split(",").length;
        if (cameras) names.append(SEEN);
        // What happened comes last. The columns after that are empty: their titles say what wrote this.
        String size = String.format(Locale.US, robot.height() > 0 ? ",%.2f x %.2f x %.2f in" : ",%.2f x %.2f in", robot.length(), robot.width(),
                robot.height());
        header = names.append(",event,Lodestar ").append(Lodestar.VERSION).append(',').append(cell(opMode)).append(size)
                .append(sorts).append('\n').toString();
        most = hardware.logs().rows();
        data = new float[columns * most];
        seen = cameras ? new SeenTags(drive.cameras(), most) : null;
        for (TagCamera each : drive.cameras()) camera("camera", each.name(), each.mount());
    }

    /** With only one servo, a claw or a gate has the same number in its own column. */
    private static boolean isShown(WatchedServo servo, List<WatchedServo> all) {
        if (!(servo.of instanceof Positions)) return false;
        for (WatchedServo other : all) if (other != servo && other.of == servo.of) return false;
        return true;
    }

    /** True for what a motor moves to a goal: a wheel at a speed, or an arm to an angle. */
    private static boolean moves(String kind) {
        return hasMotor(kind) && !kind.equals("roller");
    }

    private static boolean hasMotor(String kind) {
        return !kind.equals("servo") && !kind.equals("sensor");
    }

    /** Without the signs that hold the table and its events together. */
    private static String simple(String text) {
        return text.replaceAll("[\\r\\n]+", " ").replace('"', '\'').replace('|', '/').replace('[', '(').replace(']', ')');
    }

    /** The same for a cell of the table, which can't have a comma in it. */
    static String cell(String text) {
        return simple(text).replace(',', ' ');
    }

    private void look(Mechanism m) {
        view.value = view.goal = view.power = Double.NaN;
        view.ready = false;
        view.kind = "text";
        try {
            m.doView(view);
        } catch (RuntimeException e) {
            view.kind = "text"; // a mistake in how a team draws its mechanism must not stop the robot
        }
    }

    String opMode() {
        return opMode;
    }

    // ---- Events ----------------------------------------------------------------------------------------

    /** Writes down that something happened just now. */
    void note(String verb, String what) {
        note(verb, "", what);
    }

    void note(String verb, String lane, String what) {
        add(new Note(rows, verb, lane, what));
    }

    /** Writes down where a camera sits, as far as the robot knows that by now. */
    void camera(String verb, String name, CameraMount mount) {
        StringBuilder text = new StringBuilder("\"").append(name).append("\" ").append(mount);
        if (mount.stretch != 0) text.append(String.format(Locale.US, ", its lens %.3f", 1 + mount.stretch));
        if (!mount.measured) text.append(", a guess");
        else if (mount.inchesWithin > 0) text.append(String.format(Locale.US, ", to %.1f in and %.1f degrees", mount.inchesWithin, mount.degreesWithin));
        note(verb, text.toString());
    }

    private void add(Note note) {
        placed();
        touched();
        foundNewWay();
        notes.addLast(note);
        if (notes.size() > NOTES) notes.removeFirst();
    }

    /** Notices when somebody has said where the robot is. */
    private void placed() {
        if (drive.placings == placings) return;
        placings = drive.placings;
        note("position set", "");
    }

    /** Notices when the robot has taken its place from a wall. */
    private void touched() {
        if (drive.wallsTouched == wallsTouched) return;
        wallsTouched = drive.wallsTouched;
        add(new Note(rows, "was off", "drive", String.format(Locale.US, "%.1f in and %.1f degrees", drive.offAtWall, drive.turnedAtWall)));
    }

    /**
     * Notices when a robot on its way has looked for another one. It says why: "far off", "pushed away", "named", "another robot", or where
     * something stood in its way.
     */
    private void foundNewWay() {
        if (drive.newWays == newWays) return;
        newWays = drive.newWays;
        add(new Note(rows, "new way", "drive", drive.whyNewWay));
    }

    /** Notices when the robot tries its wheels, and what it goes by afterwards. */
    private void tested() {
        if (drive.cables.isTesting() == testing) return;
        testing ^= true;
        add(new Note(rows, testing ? "begin" : "done", "cables", "test"));
        if (!testing) note("points against each explanation: " + drive.cables.points(), "");
    }

    @Override
    public void began(Command command, boolean group) {
        String lane = lane(command, group), name = command.name();
        Note before = recent(lane, name, "stopped", 0);
        if (before != null) {
            notes.removeLastOccurrence(before); // the same command took the place of itself, so it goes on
            room++;
        } else if (hasRoom()) {
            add(new Note(rows, "begin", lane, name));
        } else {
            leftOut.add(command);
            return;
        }
        told.add(command);
    }

    @Override
    public void ended(Command command, boolean group, Scheduler.Ending how, String failure) {
        String lane = lane(command, group), name = command.name();
        String verb = how == Scheduler.Ending.OUT_OF_TIME ? "time up" : how == Scheduler.Ending.STOPPED ? "stopped"
                : failure != null ? failure : "done";
        if (leftOut.remove(command)) return;
        boolean isTold = told.remove(command);
        Note begun = recent(lane, name, "begin", 0);
        if (begun == null) {
            // What has begun in the log also ends there. Otherwise the end of the next one would look like its own.
            if (isTold) room--;
            else if (!hasRoom()) return;
            add(new Note(rows, verb, lane, name));
            return;
        }
        // It took no time at all. Code that does this on every loop is worth one line.
        Note before = recent(lane, name, "did", 2);
        if (before == null) {
            begun.verb = verb.equals("done") ? "did" : verb;
        } else {
            before.again = rows;
            notes.removeLastOccurrence(begun);
            room++;
        }
    }

    /** The last note of this kind about a command, if it is at most so many rows old. */
    private Note recent(String lane, String name, String verb, int age) {
        int left = 20;
        for (Iterator<Note> all = notes.descendingIterator(); all.hasNext() && left-- > 0; ) {
            Note n = all.next();
            if (n.again >= rows - age && n.verb.equals(verb) && n.isAbout(lane, name)) return n;
        }
        return null;
    }

    /** What a command belongs to: the first mechanism that it uses. */
    private static String lane(Command command, boolean group) {
        return group ? "steps" : command.needs().isEmpty() ? "" : command.needs().get(0).toString();
    }

    /** Code that starts a new command on every loop must not push everything else out of the log. */
    private boolean hasRoom() {
        if (room >= 1) {
            room--;
            return true;
        }
        if (!overflowed) note("warning", "So many commands begin that they are not all in the log. Something starts one on every loop.");
        overflowed = true;
        return false;
    }

    /** Somebody has pressed a button of a gamepad, or let go of it. */
    void pressed(String gamepad, String button, boolean down) {
        String which = gamepad + button;
        if (!down && unheard.remove(which)) return;
        if (down && presses < 1) {
            unheard.add(which);
            return;
        }
        if (down) presses--;
        note(down ? "begin" : "done", gamepad, button);
    }

    /** Between INIT and START, says whether the robot is ready. */
    void waits(boolean isReady) {
        if (isReady != ready) note(isReady ? "READY" : "WAIT", "");
        ready = isReady;
    }

    // ---- Every loop ------------------------------------------------------------------------------------

    void loopBegins(double seconds) {
        partEnded = seconds;
        part = 0;
    }

    /** A part of the loop is over: reading the sensors, the commands, the mechanisms or the drive motors. */
    void partEnds(double seconds) {
        parts[part++] = seconds - partEnded;
        partEnded = seconds;
    }

    /**
     * @param odometryRead 1 while the odometry works, 2 while the drive wheels stand in for it, and 0 when nothing does
     * @param gyroError what the gyro was found to count too much, in degrees per second
     * @param waiting true before START
     */
    void add(double seconds, int odometryRead, double gyroError, boolean waiting) {
        if (Double.isNaN(began)) began = last = seconds;
        else if (waiting && seconds - last < WHILE_WAITING) return;
        room = Math.min(BURST, room + STEADY * (seconds - last));
        presses = Math.min(PRESSES, presses + EACH_SECOND * (seconds - last));
        last = seconds;
        placed();
        touched();
        foundNewWay();
        tested();
        PathFollower f = drive.follower();
        Pose p = drive.pose(), to = f.target();
        Twist v = drive.odometry().velocity();
        double[] power = drive.lastPowers();
        int i = rows++ % most * columns;
        data[i++] = (float) (seconds - began);
        data[i++] = (float) p.x;
        data[i++] = (float) p.y;
        data[i++] = (float) p.headingDegrees();
        data[i++] = (float) v.vx;
        data[i++] = (float) v.vy;
        data[i++] = (float) Math.toDegrees(v.omega);
        data[i++] = f.mode().ordinal();
        data[i++] = to == null ? 0 : (float) to.x;
        data[i++] = to == null ? 0 : (float) to.y;
        data[i++] = to == null ? 0 : (float) to.headingDegrees();
        data[i++] = (float) f.positionError();
        data[i++] = (float) f.headingErrorDegrees();
        data[i++] = (float) f.distanceRemaining();
        data[i++] = (float) f.targetSpeed();
        data[i++] = f.path() == null ? 0 : (float) f.expectedSeconds();
        data[i++] = (float) f.floorGrip();
        data[i++] = (float) f.twist();
        data[i++] = (float) (1000 * f.reactionTime());
        data[i++] = (float) f.responsiveness();
        for (int k = 0; k < 4; k++) data[i++] = (float) power[k];
        data[i++] = (float) drive.voltageNow();
        data[i++] = (float) f.batteryOhms();
        data[i++] = odometryRead;
        data[i++] = (float) gyroError;
        data[i++] = drive.follower().deadMotor() + 1;
        data[i++] = drive.asked + 1;
        data[i++] = drive.asked < 0 ? 0 : (float) drive.drew;
        for (int k = 0; k < 4; k++) data[i++] = (float) (1000 * parts[k]);
        if (cameras) {
            data[i++] = drive.tagsInView();
            data[i++] = drive.localization().accepted();
            data[i++] = (float) drive.localization().positionUncertainty();
        }
        if (simulated) {
            Pose real = hardware.truePose();
            data[i++] = (float) real.x;
            data[i++] = (float) real.y;
            data[i++] = (float) real.headingDegrees();
        }
        for (int k = 0; k < mechanisms.size(); k++) {
            look(mechanisms.get(k));
            String kind = kinds.get(k);
            if (!kind.equals("roller")) data[i++] = (float) view.value;
            if (moves(kind)) data[i++] = (float) view.goal;
            if (hasMotor(kind)) data[i++] = (float) view.power;
            if (moves(kind)) data[i++] = view.ready ? 1 : 0;
        }
        for (int k = 0; k < servos.size(); k++) data[i++] = (float) servos.get(k).told;
        if (seen != null) seen.add(rows - 1, seconds, drive.newSightings(), drive.seenUpTo());
    }

    int rows() {
        return rows;
    }

    // ---- The table ---------------------------------------------------------------------------------------

    @Override
    public void writeTo(Appendable out) throws IOException {
        int first = Math.max(0, rows - most);
        List<Note> begun = new ArrayList<>(); // before the first row that is still there
        ArrayDeque<Note> left = new ArrayDeque<>(notes);
        while (!left.isEmpty() && left.peekFirst().row < first) follow(begun, left.removeFirst());
        out.append(header);
        StringBuilder line = new StringBuilder(8 * columns + 200), events = new StringBuilder();
        int next = seen == null ? 0 : seen.first();
        for (int r = first; r < rows; r++) {
            line.setLength(0);
            int i = r % most * columns;
            for (int c = 0; c < columns; c++) {
                Csv.number(line, data[i + c]);
                line.append(',');
            }
            if (seen != null) {
                next = seen.write(line, r, next);
                line.append(',');
            }
            events.setLength(0);
            if (r == first) for (Note n : begun) write(events, n);
            boolean end = r == rows - 1; // what stopped after the last loop belongs there, too
            while (!left.isEmpty() && (end || left.peekFirst().row <= r)) write(events, left.removeFirst());
            if (events.length() > 0) line.append('"').append(events).append('"');
            out.append(line.append(kinds.isEmpty() && servos.isEmpty() ? ",,,\n" : ",,,,\n"));
        }
    }

    @Override
    public void kept(Logs where, String name) {
        if (hardware.remembers()) LastRun.look(where.read(name), game);
    }

    /** Keeps the commands that have begun and not ended. */
    private static void follow(List<Note> begun, Note n) {
        if (n.verb.equals("begin")) begun.add(n);
        for (int i = 0; i < begun.size(); i++) {
            if (begun.get(i) != n && begun.get(i).isAbout(n.lane, n.what)) {
                begun.remove(i);
                return;
            }
        }
    }

    private static void write(StringBuilder b, Note n) {
        if (b.length() > 0) b.append(" | ");
        b.append(n.verb);
        if (n.verb.equals("warning") && n.lane.isEmpty()) b.append(": ").append(simple(n.what));
        else if (!n.what.isEmpty()) b.append(" [").append(simple(n.lane)).append("] ").append(simple(n.what));
    }
}
