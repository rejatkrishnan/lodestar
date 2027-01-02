package io.github.rejatkrishnan.lodestar.dashboard;

import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.season.Game;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.NavigableMap;
import java.util.TreeMap;

/** What a robot did during a run, worked out from its log: its commands, its drives, and what went wrong, in words. */
final class RunReport {
    /** A command from its beginning to its end, or a button that somebody has pressed for so long. Both are rows of the table. */
    static final class Span {
        final String lane, what;
        final int from;
        int to;

        /** "done", "stopped", "time up", "gave up", "refused" or another reason such as "no way", or "running" if it had not ended. */
        String how = "running";

        Span(String lane, String what, int from) {
            this.lane = lane;
            this.what = what;
            this.from = to = from;
        }
    }

    /** One drive to a place: along a path, or straight there. */
    static final class Drive {
        final Span command;
        boolean path;

        /** How long it is, how long it should take, and the furthest that the robot was from it. NaN if unknown. */
        double inches, planned = Double.NaN, furthest;
        int furthestAt;

        /** How far the robot was from where it should have been in the end. The turn is NaN if it gave up on the way. */
        double missed, missedTurn;

        Drive(Span command) {
            this.command = command;
            furthestAt = command.from;
        }

        double seconds(float[] time) {
            return time[command.to] - time[command.from];
        }
    }

    /** One round of driver control: the robot has picked up balls, its {@code Teleport} drives to a launch place, and launches them there. */
    static final class Round {
        /** The rows in which the round before was over, in which this one sets out for its launch place, and in which its last ball is gone. */
        final int from, setsOut, to;

        /** For so many seconds it drove to its launch place. */
        final double drives;

        Round(int from, int setsOut, int to, double drives) {
            this.from = from;
            this.setsOut = setsOut;
            this.to = to;
            this.drives = drives;
        }
    }

    /** The numbers of {@code mode} in the table. */
    static final int IDLE = 0, PATH = 1, HOLD = 2;

    final RunTable table;

    /** The row of START, and the last one. They are the same if the program was never started. */
    final int start, last;
    final List<Span> spans = new ArrayList<>();
    final List<Drive> drives = new ArrayList<>();
    final List<Round> rounds = new ArrayList<>();
    final RunLaunches launches;

    /**
     * The rows in which a robot that finds its own way set out on another one, and why: "far off" its old one, "pushed away" from its goal,
     * "named" if the team's code has named something that stands in its way, "another robot" if its camera saw one there, or the place where it ran
     * into something.
     */
    final NavigableMap<Integer, String> newWays = new TreeMap<>();
    final List<RunCheck.Finding> findings;

    /** True if somebody drove by hand. */
    final boolean byHand;

    /** How hard each wheel pushed, where 1 is the average. Null if it did not drive enough to say. */
    final double[] pushes;

    /** What stands on the field, as far as anybody knows. */
    final List<Obstacle> obstacles;

    RunReport(RunTable table, Game game) {
        this.table = table;
        obstacles = game == null ? Collections.emptyList() : table.height > 0 ? game.obstacles(table.height) : game.obstacles();
        last = lastRow();
        start = startRow();
        if (table.events.isEmpty()) guessSpans();
        else readSpans();
        boolean sticks = false;
        for (Span s : spans) {
            sticks |= s.what.equals("sticks");
            Drive d = drive(s);
            if (d != null) drives.add(d);
        }
        byHand = sticks;
        findRounds();
        RunCheck check = new RunCheck(this);
        findings = check.findings();
        pushes = check.pushes;
        launches = check.launches;
    }

    /** Seconds since START. */
    double time(int row) {
        float[] time = table.column("seconds");
        return time[row] - time[start];
    }

    /** Versions before 0.2.0 wrote one more row after STOP, with zeros instead of a position. */
    private int lastRow() {
        int n = table.rows - 1;
        float[] x = table.column("x"), y = table.column("y");
        return table.version.isEmpty() && Math.hypot(x[n] - x[n - 1], y[n] - y[n - 1]) > 3 ? n - 1 : n;
    }

    /** The row of START, or the first one in which a motor got power if the log does not say. */
    private int startRow() {
        for (RunTable.Event e : table.events) if (e.verb.equals("START")) return Math.min(last, e.row);
        if (!table.version.isEmpty() && table.column("event") != null) {
            // A long run loses its beginning. Then the robot was going from the first row on.
            for (RunTable.Event e : table.events) if (e.row == 0 && e.verb.equals("begin") && !isGamepad(e.lane)) return 0;
            return last;
        }
        float[] mode = table.column("mode");
        List<float[]> powers = new ArrayList<>();
        for (String wheel : WHEELS) powers.add(table.column(wheel, 0));
        for (RunTable.Part p : table.parts) if (p.power != null) powers.add(p.power);
        for (int i = 0; i < last; i++) {
            if (mode[i] != IDLE) return i;
            for (float[] p : powers) if (Math.abs(p[i]) > 0.01) return i;
        }
        return last;
    }

    static final String[] WHEELS = {"frontLeft", "frontRight", "backLeft", "backRight"};

    /** The program itself, if it is an autonomous, or null. Older logs do not have it. */
    Span plan() {
        for (Span s : spans) if (s.lane.equals("steps") && s.what.equals("plan")) return s;
        return null;
    }

    /** True if it says how long somebody has pressed a button, and not what the robot did. */
    static boolean isGamepad(String lane) {
        return lane.startsWith("gamepad");
    }

    // ---- Commands ----------------------------------------------------------------------------------------

    private void readSpans() {
        List<Span> open = new ArrayList<>();
        for (RunTable.Event e : table.events) {
            int row = Math.min(e.row, last);
            boolean begins = e.verb.equals("begin"), did = e.verb.equals("did"), newWay = e.verb.equals("new way");
            if (newWay) newWays.put(row, e.what);
            if (e.what.isEmpty() || newWay || e.verb.equals("warning") || e.verb.equals("was off") || e.verb.equals("answers")
                    || e.verb.startsWith("camera")) continue;
            Span s = null;
            for (int i = 0; i < open.size() && !begins && !did && s == null; i++) {
                if (open.get(i).lane.equals(e.lane) && open.get(i).what.equals(e.what)) s = open.remove(i);
            }
            if (s == null) {
                // One that ended without a beginning took no time, or it began before this log does.
                s = new Span(e.lane, e.what, row);
                spans.add(s);
            }
            if (begins) open.add(s);
            else s.how = did ? "done" : e.verb;
            s.to = row;
        }
        for (Span s : open) s.to = last;
    }

    /** Older logs only say what the drive was doing. */
    private void guessSpans() {
        float[] mode = table.column("mode"), left = table.column("distanceLeft", 0);
        float[] tx = table.column("targetX", 0), ty = table.column("targetY", 0), th = table.column("targetHeading", 0);
        float[] seconds = table.column("seconds");
        Span now = null;
        for (int i = 1; i <= last; i++) {
            boolean path = mode[i] == PATH && (mode[i - 1] != PATH || left[i] > left[i - 1] + 3);
            boolean spot = mode[i] == HOLD && (mode[i - 1] == IDLE || mode[i - 1] == HOLD
                    && (Math.hypot(tx[i] - tx[i - 1], ty[i] - ty[i - 1]) > 1 || Math.abs(turn(th[i] - th[i - 1])) > 5));
            // On its last loop before the end a robot is already closer than it drives in a loop or two.
            double loop = seconds[i] - seconds[i - 1];
            boolean early = mode[i] == HOLD && mode[i - 1] == PATH && left[i - 1] > 1 + 2 * loop * speed(i - 1);
            if (now != null && now.how.equals("running") && mode[i] == HOLD && (isThere(i) || early)) {
                now.to = i;
                now.how = early ? "gave up" : "done";
            }
            if (now != null && (mode[i] == IDLE || path || spot)) {
                if (now.how.equals("running")) {
                    now.to = i;
                    now.how = "stopped";
                }
                now = null;
            }
            if (!path && !spot) continue;
            now = new Span("drive", path ? "path of " + Math.round(left[i]) + " in" : String.format(Locale.US,
                    "go to (%.1f, %.1f, %.0f deg)", tx[i], ty[i], th[i]), i);
            spans.add(now);
        }
        if (now != null && now.how.equals("running")) now.to = last;
    }

    /** True if the robot stands where it should, about as {@code PathFollower} sees it. */
    private boolean isThere(int i) {
        double off = Math.abs(table.column("positionError", 0)[i]), turned = Math.abs(table.column("headingError", 0)[i]);
        return off < 0.5 && turned < 1.5 && speed(i) < 3;
    }

    /** How fast the robot was, in in/s. */
    private double speed(int i) {
        return Math.hypot(table.column("forwardSpeed", 0)[i], table.column("leftSpeed", 0)[i]);
    }

    // ---- Rounds ------------------------------------------------------------------------------------------

    /** Whoever was at the launch place for fewer seconds hasn't launched anything there. And whoever drives for fewer is there already. */
    private static final double LAUNCHES = 0.25;

    private void findRounds() {
        int from = -1; // a long run loses its beginning, and then nobody knows how long the first round took
        for (RunTable.Event e : table.events) if (e.verb.equals("START")) from = start;
        for (Span s : spans) {
            if (!isTrip(s)) continue;
            double drives = 0;
            for (Span d : spans) if (findsItsWay(d) && d.from >= s.from && d.to <= s.to) drives += time(d.to) - time(d.from);
            if (time(s.to) - time(s.from) - drives < LAUNCHES) continue; // somebody has stopped it on its way
            Round before = rounds.isEmpty() || drives > LAUNCHES ? null : rounds.remove(rounds.size() - 1);
            if (before != null) rounds.add(new Round(before.from, before.setsOut, s.to, before.drives)); // it launches the rest
            else if (from >= 0) rounds.add(new Round(from, s.from, s.to, drives));
            from = s.to;
        }
    }

    /** True for a command of {@code Teleport} that drives to a launch place, and launches there. */
    private static boolean isTrip(Span s) {
        return s.what.equals("teleport, safe") || s.what.equals("teleport, aggressive") || s.what.equals("teleport, last launch");
    }

    // ---- Drives ------------------------------------------------------------------------------------------

    /** What a command drove, or null if it did not drive to a place. */
    private Drive drive(Span s) {
        if (!s.lane.equals("drive")) return null;
        if (s.what.equals("sticks") || s.what.equals("hold position") || s.what.equals("stop") || squaresUp(s)) return null;
        if (s.how.equals("nowhere to go") || s.how.equals("no way")) return null;
        float[] mode = table.column("mode"), off = table.column("positionError", 0), left = table.column("distanceLeft", 0);
        float[] planned = table.column("pathSeconds");
        Drive d = new Drive(s);
        boolean goes = false, finds = findsItsWay(s), begins = finds;
        double remaining = 0;
        // The next command may already drive in the row in which this one ended.
        int end = s.how.equals("running") ? s.to : Math.max(s.from, s.to - 1), driving = end;
        for (int i = s.from; i <= end; i++) {
            goes |= mode[i] != IDLE;
            if (mode[i] != PATH) continue;
            d.path = true;
            remaining = left[i];
            d.inches = Math.max(d.inches, left[i]);
            if (planned != null && planned[i] > 0 && (!finds || Double.isNaN(d.planned))) d.planned = planned[i];
            // A robot that already drives can't turn off at once. So the way that it finds begins a little further on.
            boolean began = begins;
            begins = finds && (begins || newWays.containsKey(i)) && Math.abs(off[i]) >= BEGINS;
            if (began || begins || Math.abs(off[i]) <= d.furthest) continue;
            d.furthest = Math.abs(off[i]);
            d.furthestAt = i;
        }
        if (!goes && !s.how.equals("refused")) return null;
        if (!d.path) {
            // When the nearest place of a path that begins far away is its end, the robot goes straight there.
            d.path = mode[s.from] == HOLD && planned != null && planned[s.from] > 0;
            d.furthest = d.path ? Math.abs(off[s.from]) : Double.NaN;
            d.inches = mode[s.from] == HOLD ? off[s.from] : 0;
        }
        int stood = stoodStill(s);
        // At the end of a path it first tries to stop exactly. If it did not, it gave up on the way.
        while (driving > s.from && mode[driving] == HOLD) driving--;
        boolean early = s.how.equals("gave up") && remaining > 0.5 && mode[driving] == PATH && time(end) - time(driving) < 0.2;
        d.missed = early ? remaining : stood < 0 ? Double.NaN : Math.abs(off[stood]);
        d.missedTurn = early || stood < 0 ? Double.NaN : Math.abs(table.column("headingError", 0)[stood]);
        return d;
    }

    /** A way that a robot finds while it drives begins more than so many inches from it, or right there. */
    private static final double BEGINS = 1.5;

    /** True for a command that finds its own way to a place. */
    static boolean findsItsWay(Span s) {
        return s.lane.equals("drive") && s.what.startsWith("find way");
    }

    /** True for one that looks out for other robots on its way. */
    static boolean isSafe(Span s) {
        return findsItsWay(s) && s.what.endsWith(", safe");
    }

    /** True for a command that takes the robot's place from a wall. */
    static boolean squaresUp(Span s) {
        return s.lane.equals("drive") && s.what.startsWith("square up");
    }

    /** The last row in which the robot held the place where a drive ended, or -1. */
    private int stoodStill(Span s) {
        float[] mode = table.column("mode"), tx = table.column("targetX", 0), ty = table.column("targetY", 0);
        float[] vx = table.column("forwardSpeed", 0), vy = table.column("leftSpeed", 0);
        if (mode[s.to] != HOLD && (s.to == s.from || mode[s.to - 1] != HOLD)) return -1;
        boolean stays = mode[s.to] == HOLD && Math.hypot(tx[s.to] - tx[s.to - 1], ty[s.to] - ty[s.to - 1]) < 0.01;
        int end = stays ? s.to : s.to - 1;
        int best = end;
        double slowest = Double.MAX_VALUE;
        for (int i = end; i <= last && mode[i] == HOLD && tx[i] == tx[end] && ty[i] == ty[end]; i++) {
            if (table.column("seconds")[i] - table.column("seconds")[end] > 0.4) break; // later, something may push it
            double speed = Math.hypot(vx[i], vy[i]);
            if (speed > slowest + 0.3) continue;
            slowest = Math.min(speed, slowest);
            best = i;
        }
        return best;
    }

    /** An angle in degrees between -180 and 180. */
    static double turn(double degrees) {
        double a = degrees % 360;
        return a > 180 ? a - 360 : a < -180 ? a + 360 : a;
    }
}
