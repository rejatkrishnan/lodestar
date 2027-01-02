package io.github.rejatkrishnan.lodestar.dashboard;

import io.github.rejatkrishnan.lodestar.Words;
import io.github.rejatkrishnan.lodestar.control.DriveModel;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.season.Game;
import io.github.rejatkrishnan.lodestar.tuning.CameraCalibrator;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/** Finds what went wrong in a run, and says it in words, with what to do about it. */
final class RunCheck {
    /** Something that has to be fixed, something worth a look, and something that is only good to know. */
    enum Kind { BAD, LOOK, NOTE }

    static final class Finding {
        final Kind kind;

        /** The rows of the table where it was, each time from the first to the last one. */
        final List<int[]> places;

        /** What happened, and what to do. Code is between `two of these`. */
        final String what, advice;

        Finding(Kind kind, List<int[]> places, String what, String advice) {
            this.kind = kind;
            this.places = places;
            this.what = what;
            this.advice = advice;
        }

        int from() {
            return places.get(0)[0];
        }
    }

    /** A robot this far from its path, in inches, is worth a word, and one this far something serious. */
    private static final double OFF = 1.5, FAR_OFF = 4;

    /** Motors cannot change the speed of a robot by so much, in in/s, within this many seconds. */
    private static final double HIT = 22, AT_ONCE = 0.045;

    /** The odometry may miss a reading now and then, but not for this many seconds. */
    private static final double SILENT = 0.1;

    /** An odometry wheel has been stuck for no longer than this when the robot notices it, in seconds. */
    private static final double NOTICED_AFTER = 0.5;

    /** After the robot has tried its wheels, it says what is wrong within so many seconds. */
    private static final double SAID_AFTER = 0.5;

    /** What counts as shaking: how fast it goes back and forth in in/s, with how much power, and for how many seconds. */
    private static final double SHAKES = 2.5, SHAKES_POWER = 0.2, SHAKES_FOR = 0.7;

    /**
     * Nobody moves a stick back and forth this many times a second. And two robots that push each other swing more slowly, too. That happens all
     * the time while somebody drives.
     */
    private static final double BY_HAND = 7.5;

    /** The same for a robot that should stand still: on average it may move so fast, in in/s, with so much power. */
    private static final double RESTLESS = 1.4, RESTLESS_POWER = 0.05;

    /** A mechanism shakes if its motor changes its power by so much, so many times in a row. */
    private static final double SWINGS_POWER = 0.5, SWINGS = 8;

    /** A ball that leaves a wheel which is off its speed by more than this share lands too short or too far, by about twice that share. */
    private static final double WRONG_SPEED = 0.03;

    /** So many balls say something about a launcher. The robot did its part if they left within this share of its speed, and it stood so still. */
    private static final double MANY_BALLS = 4, SAME_SPEED = 0.01, SAME_PLACE = 0.5, SAME_HEADING = 1;

    /** It stands while it is slower than this, in inches and in degrees per second. */
    private static final double STANDS = 2, STANDS_STRAIGHT = 10;

    /** A floor with less than this share of the grip that the robot was tuned with is worth a word. */
    private static final double SLIPPERY = 0.6;

    /** Motors that react so many milliseconds later than in Auto Tune are worth a word. A slow start looks like less than that. */
    private static final double LATE = 18;

    /** Seconds that one loop, or most of the loops, should not take. */
    private static final double SLOW_LOOP = 0.06, SLOW_LOOPS = 0.025;

    /** During one loop of so many seconds the robot loses its way. */
    private static final double VERY_SLOW = 0.15;

    /** So many seconds before the robot says something about a hub, that hub did not answer. */
    private static final double HUB_SILENT = 0.4;

    /** What the robot says about a hub as long as that does not answer. */
    private static final String NO_ANSWER = " does not answer.";

    /** REV says that a hub may shut down soon when the battery is this low while the robot works. */
    private static final double WEAK = 9, EMPTY = 12;

    /** With so many ohms inside, a battery is worn out, or a plug between it and the hub is bad. A good one in a robot has about 0.1. */
    private static final double WORN = 0.19;

    private final RunReport run;
    private final RunTable table;
    private final int start, last;
    private final float[] time, x, y, heading, vx, vy, mode, off;
    private final float[] read; // 0 where a reading of the odometry failed, and 2 where the drive wheels stood in for it. Null in old logs
    private final double[] fx, fy; // speed on the field
    private final List<Finding> all = new ArrayList<>();

    /** How hard each wheel pushed, where 1 is the average. Null if the robot did not drive enough to say. */
    double[] pushes;

    /** The balls that it has launched. */
    RunLaunches launches;

    /** True if one of them pushed much less than the others. */
    private boolean lame;

    /** In this row, something held one of its corners back. Or -1. */
    private int cornerHeld = -1;

    /** The rows in which a drive motor was dead. Before that, the robot may have driven for a moment without noticing it. */
    private final boolean[] three;

    /** True if there are such rows. What the robot learned about itself in this run is less sure then. */
    private boolean lost;

    private final List<int[]> silences = new ArrayList<>(), hits = new ArrayList<>(), shakes = new ArrayList<>();

    /** From where the robot was beside a path when that began, to where it was on it. */
    private final List<int[]> beginnings = new ArrayList<>();

    /** Where something that the robot touched held it off its path. */
    private final List<int[]> touches = new ArrayList<>();

    /** From where the robot ran into something that is not on its map, to where it found a way around that. */
    private final List<int[]> inItsWay = new ArrayList<>();

    /** Where one of the hubs did not answer, or was without power. */
    private final List<int[]> outages = new ArrayList<>();

    /** Where the robot tried out what its cables do, because it did not drive the way it should. */
    private final List<int[]> tests = new ArrayList<>();

    /** The row from which on it did not follow programs any more, because of its cables or its odometry. */
    private int onlySticks = Integer.MAX_VALUE;

    RunCheck(RunReport run) {
        this.run = run;
        table = run.table;
        start = run.start;
        last = run.last;
        time = table.column("seconds");
        x = table.column("x");
        y = table.column("y");
        heading = table.column("heading");
        vx = table.column("forwardSpeed", 0);
        vy = table.column("leftSpeed", 0);
        mode = table.column("mode");
        off = table.column("positionError", 0);
        read = table.column("odometryRead");
        three = new boolean[table.rows];
        fx = new double[table.rows];
        fy = new double[table.rows];
        for (int i = 0; i < table.rows; i++) {
            double c = Math.cos(Math.toRadians(heading[i])), s = Math.sin(Math.toRadians(heading[i]));
            fx[i] = vx[i] * c - vy[i] * s;
            fy[i] = vx[i] * s + vy[i] * c;
        }
    }

    /** Everything worth telling, the most serious first. */
    List<Finding> findings() {
        hubs();
        cables();
        odometry();
        gyro();
        ways();
        hits();
        motors();
        wheels();
        floor();
        frame();
        reaction();
        shaking();
        beginnings();
        offThePath();
        driving();
        refusals();
        walls();
        waiting();
        mechanisms();
        launches();
        unfinished();
        cameras();
        warnings();
        tries();
        loops();
        battery();
        Collections.sort(all, (a, b) -> a.kind != b.kind ? a.kind.compareTo(b.kind) : Integer.compare(a.from(), b.from()));
        return all;
    }

    private void add(Kind kind, int from, int to, String what, String advice) {
        add(kind, Collections.singletonList(new int[] {from, to}), what, advice);
    }

    private void add(Kind kind, List<int[]> places, String what, String advice) {
        all.add(new Finding(kind, places, what, advice));
    }

    private static String say(String format, Object... numbers) {
        return String.format(Locale.US, format, numbers);
    }

    /** The first row at this time or later. */
    private int rowAt(double seconds) {
        int i = Arrays.binarySearch(time, 0, last + 1, (float) seconds);
        return Math.max(0, Math.min(last, i < 0 ? -i - 1 : i));
    }

    /** The last one so far, or null if there is none. */
    private static int[] latest(List<int[]> spans) {
        return spans.isEmpty() ? null : spans.get(spans.size() - 1);
    }

    private boolean isNear(List<int[]> spans, int from, int to, double before) {
        for (int[] s : spans) if (time[s[1]] > time[from] - before && s[0] <= to) return true;
        return false;
    }

    /** What the robot has said about its hubs. Whatever else goes wrong at such a moment has the same reason. */
    private void hubs() {
        Map<String, String> said = new LinkedHashMap<>();
        Map<String, List<int[]>> places = new HashMap<>();
        for (RunTable.Event e : table.events) {
            if (!e.lane.startsWith("hub ")) continue;
            List<int[]> its = places.computeIfAbsent(e.lane, lane -> new ArrayList<>());
            int row = Math.min(e.row, last), from = row;
            if (e.verb.equals("answers")) { // it was all right again before START
                said.remove(e.lane);
                its.clear();
                continue;
            }
            // It takes a moment until the robot is sure. And while it waits for an answer, it does nothing else.
            while (from > 0 && time[row] - time[from] < HUB_SILENT) from--;
            boolean goesOn = said.containsKey(e.lane) && said.get(e.lane).contains(NO_ANSWER);
            if (goesOn) its.get(its.size() - 1)[1] = row;
            else its.add(new int[] {from, row});
            if (e.what.contains(NO_ANSWER)) its.get(its.size() - 1)[1] = last;
            said.put(e.lane, e.what);
        }
        for (Map.Entry<String, String> each : said.entrySet()) {
            String[] text = each.getValue().split("\\. ", 2);
            add(Kind.BAD, places.get(each.getKey()), text[0], text.length < 2 ? "" : text[1]);
            outages.addAll(places.get(each.getKey()));
        }
        silences.addAll(outages);
    }

    // ---- Knowing where it is -----------------------------------------------------------------------------

    private static final String ONLY_STICKS = "the robot only follows the sticks";

    /** What it says when a mistake in the team's code ended the program. */
    private static final String CRASHED = "The program ended with an error";

    /** What the robot found out about its cables is among the {@link #warnings()}. It also explains other things that are in the log. */
    private void cables() {
        for (RunReport.Span s : run.spans) if (s.lane.equals("cables")) tests.add(new int[] {s.from, s.to});
        for (RunTable.Event e : table.events) {
            if (e.verb.equals("warning") && e.what.contains(ONLY_STICKS)) onlySticks = Math.min(onlySticks, e.row);
        }
    }

    /** True if the robot did not do this because of its cables or its odometry. That is told already. */
    private boolean onlyFollowedSticks(RunReport.Span command) {
        return command.to >= onlySticks - 3; // the command may end a moment before the robot says why
    }

    /** What the robot itself has said about its odometry when that did not work. */
    private final List<RunTable.Event> aboutOdometry = new ArrayList<>();

    private void odometry() {
        if (read == null) return;
        List<int[]> missing = new ArrayList<>();
        int from = -1, failed = 0;
        double longest = 0, alone = 0, blind = 0; // seconds: with nothing to go by in this one, and in the worst one
        for (int i = start; i <= last; i++) {
            if (read[i] != 1) {
                if (!isNear(outages, i, i, 0.5)) failed++;
                if (from < 0) from = i;
                if (read[i] == 0 && i > start) alone += time[i] - time[i - 1];
                if (i < last) continue;
            }
            if (from < 0) continue;
            double seconds = time[i] - time[from];
            if (seconds > SILENT) {
                // The drive wheels know nearly as well where it is. When the odometry is back, it may find out that it is somewhere else.
                silences.add(new int[] {alone > SILENT ? from : i, i});
                if (!isNear(outages, from, i, 0.5)) {
                    missing.add(new int[] {from, i});
                    longest = Math.max(longest, seconds);
                    blind = Math.max(blind, alone);
                }
            }
            from = -1;
            alone = 0;
        }
        String cables = "A loose plug is the usual reason. Push in the plugs of the odometry, and secure them with a zip tie or"
                + " tape.";
        int n = missing.size();
        String stuck = null;
        for (RunTable.Event e : table.events) {
            boolean wheel = e.what.contains("stopped rolling");
            if (!e.verb.equals("warning") || !wheel && !e.what.startsWith("The Pinpoint") && !e.what.startsWith("The odometry")) continue;
            boolean then = false;
            for (int[] m : missing) then |= e.row <= m[1] && (e.row >= m[0] || m[0] <= start + 1);
            if (then || e.row < start) aboutOdometry.add(e); // if it was all right again before START, there is nothing to tell
            String[] said = e.what.split("(?<=\\.) ");
            if (!then || said[0].contains("not answer") || said[0].contains("stopped sending")) continue;
            if (wheel) {
                stuck = said[0].substring(0, said[0].length() - 1);
                cables = said[1];
            } else {
                cables = said[0] + " " + (e.what.contains("cable") ? cables : said[1]);
            }
        }
        // Until the robot notices a wheel that is stuck, it seems to brake at once. Then its drive wheels also tell where it is by now.
        if (stuck != null) for (int[] m : missing) silences.add(new int[] {rowAt(time[m[0]] - NOTICED_AFTER), m[0]});
        if (n > 0) {
            boolean never = missing.get(0)[0] <= start + 1 && missing.get(0)[1] == last;
            String what = stuck != null ? stuck : never ? "The odometry did not answer in this run"
                    : say("The odometry did not answer for %.1f s", longest) + (n == 1 ? "" : say(", and %d times in all", n));
            boolean helped = blind <= SILENT;
            add(Kind.BAD, missing, what + (helped ? ". The robot went by its drive wheels instead" : ""), cables + (helped
                    ? " Drive wheels slip, so it may have been a few inches off its path."
                    : " Next time, the drive wheels can stand in for it: plug in the encoder cables of all four drive motors, and run Auto"
                    + " Tune."));
        } else if (failed > 5 && failed > 0.01 * (last - start)) {
            add(Kind.LOOK, start, last, say("%d readings of the odometry failed", failed), cables);
        }
    }

    private void gyro() {
        float[] error = table.column("gyroError");
        if (error == null || Math.abs(error[last]) < 0.05) return;
        int at = start;
        while (at < last && Math.abs(error[at]) < 0.05) at++;
        add(Kind.NOTE, at, at, say("The gyro counted %.2f degrees a second too much. Lodestar noticed, and takes it out from here"
                + " on", Math.abs(error[last])), "Somebody touched the robot while its gyro calibrated. After INIT, hands off until it"
                + " says READY.");
    }

    /** How far the position jumped in this row, compared with how fast the robot was. */
    private double jump(int i) {
        double dt = time[i] - time[i - 1];
        return Math.hypot(x[i] - x[i - 1] - (fx[i] + fx[i - 1]) / 2 * dt, y[i] - y[i - 1] - (fy[i] + fy[i - 1]) / 2 * dt);
    }

    // ---- Leaving the path --------------------------------------------------------------------------------

    /** Looks for changes in speed that no motor can make. */
    private void hits() {
        int before = start;
        for (int i = start + 1; i <= last; i++) {
            while (time[i] - time[before] > AT_ONCE) before++;
            double change = Math.hypot(fx[i] - fx[before], fy[i] - fy[before]);
            if (mode[i] == RunReport.IDLE || change < HIT || time[i] - time[i - 1] > AT_ONCE) continue;
            if (read != null && read[i] == 2) continue; // it was a drive wheel that slipped
            int[] latest = latest(hits);
            if (latest != null && time[before] - time[latest[1]] < 0.5) latest[1] = i;
            else hits.add(new int[] {before, i});
        }
        for (int[] hit : hits) {
            if (run.byHand || isNear(silences, hit[0], hit[1], 0.5)) continue; // a driver knows, and it happens all the time
            if (isNear(inItsWay, hit[0], hit[1], 0)) continue; // it ran into that
            double change = 0, away = 0;
            int first = hit[0], until = rowAt(time[hit[1]] + 1), back = hit[1];
            String at = null;
            for (int i = first; i <= hit[1]; i++) {
                change = Math.max(change, Math.hypot(fx[i] - fx[first], fy[i] - fy[first]));
                if (at == null) at = neighbor(i);
            }
            for (int i = hit[1]; i <= until && mode[i] != RunReport.IDLE; i++) {
                double now = off(i);
                away = Math.max(away, now);
                if (now > 0.5) back = i;
            }
            String what = (at == null ? "Something hit the robot" : "The robot ran into " + at)
                    + say(". Its speed changed by %.0f in/s at once", change) + (away < 0.5 ? "" : say(", and it was %.1f in off", away));
            boolean returned = away >= 0.5 && back < until;
            String advice = returned ? say("It was back after %.1f s.", time[back] - time[first]) : "";
            if (at != null) advice += " If that is not on purpose, keep the path further away from there.";
            else if (!returned) advice = "Another robot or a game piece can do that.";
            add(away > OFF && (at != null || !returned) ? Kind.BAD : Kind.LOOK, first, back, what, advice.trim());
        }
    }

    /** A robot that runs into something has found a way around that after so many seconds, or less. */
    private static final double FINDS_ANOTHER = 1.5;

    private static final Pattern PLACE = Pattern.compile("\\((-?[0-9.]+), (-?[0-9.]+)\\)");

    /** What stood in the way of a robot that finds its own way, and is not on its map. */
    private void ways() {
        for (Map.Entry<Integer, String> found : run.newWays.entrySet()) {
            Matcher place = PLACE.matcher(found.getValue());
            if (!place.matches()) continue;
            int to = found.getKey(), from = Math.max(start, rowAt(time[to] - FINDS_ANOTHER));
            inItsWay.add(new int[] {from, to});
            tell(run.byHand ? Kind.NOTE : Kind.LOOK, from, to, say("Something stood in the robot's way near x = %.0f, y = %.0f. The robot found"
                    + " another way", Double.parseDouble(place.group(1)), Double.parseDouble(place.group(2))), null, "If nothing was there, the"
                    + " robot was somewhere else than it thought. " + Words.code("If something always stands there, name it with"
                    + " `robot.drive.avoid(...)`. Then the robot doesn't run into it first.", "If something always stands there, draw a path"
                    + " around it."));
        }
    }

    /** How far the robot is from where it should be, or 0 while it is still on its way straight to a place. */
    private double off(int i) {
        return mode[i] == RunReport.PATH || mode[i] == RunReport.HOLD && holds(i) ? Math.abs(off[i]) : 0;
    }

    private boolean[] held;

    /** True once the robot has come to the end of a path, or has nearly stopped at the place that it drives straight to. */
    private boolean holds(int row) {
        if (held == null) {
            held = new boolean[table.rows];
            float[] tx = table.column("targetX", 0), ty = table.column("targetY", 0);
            for (int i = 1; i < held.length; i++) {
                if (mode[i] != RunReport.HOLD) continue;
                boolean there = Math.abs(off[i]) < 0.6 && (Math.hypot(vx[i], vy[i]) < 10 || hasArrived(i));
                held[i] = there || held[i - 1] && Math.hypot(tx[i] - tx[i - 1], ty[i] - ty[i - 1]) < 0.1;
            }
        }
        return held[row];
    }

    /** How far the position jumped just before this row, if that explains most of the distance from the path. Otherwise 0. */
    private double jumpBefore(int row, double away) {
        for (int i = Math.max(start + 1, rowAt(time[row] - 0.1)); i <= Math.min(last, row + 1); i++) {
            if (jump(i) >= 0.6 * away) return jump(i);
        }
        return 0;
    }

    /** Looks for paths that began somewhere else than where the robot was. */
    private void beginnings() {
        for (int from : run.newWays.keySet()) {
            int to = from;
            while (to < last && Math.abs(off[to]) >= OFF) to++;
            beginnings.add(new int[] {from, to});
        }
        for (int k = 0; k < run.drives.size(); k++) {
            RunReport.Drive d = run.drives.get(k);
            int from = d.command.from, to = from;
            double away = Math.abs(off[from]);
            if (!d.path || away < OFF || isNear(silences, from, from, 2) || isNear(hits, from, from, 1)
                    || jumpBefore(from, away) > 0) continue;
            while (to < d.command.to && Math.abs(off[to]) >= OFF) to++;
            beginnings.add(new int[] {from, to});
            if (RunReport.findsItsWay(d.command)) continue; // it begins where the robot can turn off, and that is on purpose
            // If the one before it did not get there, that is told.
            RunReport.Span before = k == 0 ? null : run.drives.get(k - 1).command;
            if (before != null && !before.how.equals("done")) continue;
            boolean atWall = false;
            for (RunReport.Span s : run.spans) atWall |= RunReport.squaresUp(s) && s.to <= from && (before == null || s.from >= before.to);
            tell(away > FAR_OFF ? Kind.BAD : Kind.LOOK, from, to, say("The robot was %.1f in away from its path when that began", away),
                    d.command.what, (mode[from] == RunReport.HOLD ? "The end was the nearest place on it, so the robot drove straight"
                    + " there. " : "") + (atWall ? "`squareUp()` leaves the robot at the wall. Begin the path there, or go to its beginning"
                    + " with `goTo(...)`." : "Begin a path where the one before it ends, or check " + startPose() + " if it is the first one."));
        }
    }

    private void offThePath() {
        List<int[]> slid = new ArrayList<>(), left = new ArrayList<>();
        for (int i = start; i <= last; i++) {
            if (off(i) < OFF) continue;
            int from = i, to = i;
            for (; i <= last && time[i] - time[to] < 0.5 && mode[i] != RunReport.IDLE; i++) if (off(i) >= OFF) to = i;
            // While somebody drives, it is more likely that another robot has pushed it past the end.
            if (!isExplained(from, to)) (hasArrived(from) && !run.byHand ? slid : left).add(new int[] {from, to});
        }
        tell(slid, "The robot slid %.1f in past the end of its path", unlessLame(slid, "Run Auto Tune again, on the floor that it drives"
                + " on. If it still slides, lower **Grip** on the dashboard to 0.5, and clean the rollers of the wheels."));
        String beside = null;
        for (int[] each : left) {
            String touched = null;
            for (int i = each[0]; i <= each[1] && touched == null; i++) touched = neighbor(i);
            if (touched == null) continue;
            beside = touched;
            touches.add(each);
        }
        tell(left, "The robot was %.1f in off its path", beside != null
                ? "It touched " + beside + ". A robot that turns needs more room than one that goes straight."
                : unlessLame(left, "Something pushed it or was in its way, or its wheels slipped. If that happens at the same place"
                + " every time, let it drive slower there with `maxSpeed(...)`."));
    }

    private String unlessLame(List<int[]> places, String advice) {
        for (int[] each : places) {
            if (isLame(each[0], each[1])) return "It had only three motors then, and that is the most likely reason.";
        }
        return lame ? "Its weak wheel is the most likely reason." : advice;
    }

    private String unlessLame(int from, int to, String advice) {
        return unlessLame(Collections.singletonList(new int[] {from, to}), advice);
    }

    /** True if a drive motor was dead between these rows. */
    private boolean isLame(int from, int to) {
        for (int i = from; i <= to; i++) if (three[i]) return true;
        return false;
    }

    private void tell(List<int[]> places, String what, String advice) {
        if (places.isEmpty()) return;
        double worst = 0;
        for (int[] each : places) for (int i = each[0]; i <= each[1]; i++) worst = Math.max(worst, off(i));
        add(worst > FAR_OFF && !run.byHand ? Kind.BAD : Kind.LOOK, places, say(what, worst) + (places.size() == 1 ? ""
                : say(". That was the worst of %d times", places.size())), advice);
    }

    /** True if the robot had been on a path just before this row, and now holds its end. */
    private boolean hasArrived(int row) {
        for (int i = row; i >= 0 && time[row] - time[i] < 0.6; i--) {
            if (mode[i] == RunReport.PATH) return mode[row] == RunReport.HOLD;
        }
        return false;
    }

    /** True if it is clear why the robot was off its path from one row to another, and that is told. */
    private boolean isExplained(int from, int to) {
        if (isNear(silences, from, to, 2) || isNear(hits, from, to, 1) || isNear(tests, from, to, 2) || isNear(inItsWay, from, to, 1)) return true;
        for (int i = Math.max(start + 1, rowAt(time[from] - 0.7)); i <= from; i++) {
            if (time[i] - time[i - 1] > VERY_SLOW) return true;
        }
        double jumped = jumpBefore(from, off(from));
        if (jumped > 0) {
            add(Kind.NOTE, from, to, say("The robot found out that it was %.1f in from where it thought", jumped),
                    "A camera, or the correction of the gyro at a stop, does that. It then drove to the right place.");
            return true;
        }
        if (isNear(beginnings, from, to, 0)) return true;
        RunReport.Drive on = null;
        for (RunReport.Drive d : run.drives) if (d.command.from <= from) on = d;
        if (on == null) return false;
        return on.command.how.equals("gave up") && to >= on.command.to - 3;
    }

    private void driving() {
        String unknown = "Say where it starts with " + startPose() + ", or let its camera see an AprilTag first.";
        for (RunReport.Drive d : run.drives) {
            RunReport.Span c = d.command;
            double took = d.seconds(time);
            String at = neighbor(c.to);
            boolean silent = isNear(silences, c.from, c.to, 0), shook = isNear(shakes, c.from, c.to, 0);
            boolean touched = isNear(touches, c.from, c.to, 0) || isNear(tests, c.from, c.to, 0); // that also made it slow
            if (c.how.equals("refused")) {
                if (onlyFollowedSticks(c)) continue;
                tell(Kind.BAD, c.from, c.to, "The robot did not drive, because it did not know where it is", c.what, unknown);
            } else if (c.how.equals("time up")) {
                String had = d.planned > 0 ? say("It should have taken %.1f s, and it had %.1f s.", d.planned, took)
                        : say("It had %.1f s.", took);
                tell(at == null ? Kind.LOOK : Kind.NOTE, c.to, c.to, "A time limit stopped the robot on its way", c.what, had
                        + (at == null ? " If that is too short, change the number in `timeout(...)`."
                        : " It stood at " + at + ". That is fine if it was meant to push against that."));
            } else if (c.how.equals("gave up") && !silent && d.missed > (Double.isNaN(d.missedTurn) ? 0.5 : 1)) {
                boolean slow = d.planned > 0 && took > 2 * d.planned + 2.4; // PathFollower waits no longer than that
                String then = (slow ? say("After %.1f s instead of %.1f s", took, d.planned) : "It had not got any closer for a second, so")
                        + (run.byHand ? " it stopped trying. " : " the program went on with its next step. ");
                String why = at == null ? shook ? "It shook instead of driving on."
                        : unlessLame(c.from, c.to, "Something was in its way, or its wheels had no grip.")
                        : "It stood at " + at + (turns(c) ? noRoom(at) : d.path ? ". If it is not meant to push against that, end the path"
                        + " further away. If it is, `.timeout(...)` saves time."
                        : ". `goTo` drives straight. " + Words.code("`findWayTo`", "The block `lodestar.Auto.findWayTo`")
                        + " drives around what stands on the field.");
                tell(at == null && !run.byHand ? Kind.BAD : Kind.LOOK, Math.max(c.from, rowAt(time[c.to] - 1)), c.to,
                        say("The robot gave up %.1f in before it was there", d.missed), c.what, then + why);
            } else if ((c.how.equals("done") || c.how.equals("gave up")) && !silent && (d.missed > 0.7 || d.missedTurn > 2.5)) {
                String missed = say("The robot stopped %.1f in and %.1f degrees from where it should", d.missed, d.missedTurn);
                tell(Kind.LOOK, c.to, c.to, missed, c.what,
                        unlessLame(c.from, c.to, "Something may have been in its way. If it always does that, run Auto Tune again."));
            } else if (c.how.equals("done") && !silent && !touched && !lame && !isLame(c.from, c.to) && usualGrip > SLIPPERY
                    && took > 1.3 * d.planned + 0.8 && !isNear(inItsWay, c.from, c.to, 0)) {
                boolean named = run.newWays.subMap(c.from, true, c.to, true).containsValue("named"), safe = RunReport.isSafe(c);
                tell(safe && !shook ? Kind.NOTE : Kind.LOOK, c.from, c.to, say("This drive took %.1f s instead of %.1f s", took, d.planned),
                        c.what, shook ? "It shook on the way." : named ? "Something that `avoid(...)` names stood in its way."
                        : safe ? "In safe mode, it waits for robots that its camera sees, or drives around them."
                        : "Something held the robot back, such as another robot or a weak battery.");
            }
        }
    }

    /** In less than so many seconds, nobody presses a button twice. Otherwise, the same one has started both commands. */
    private static final double PRESSES = 0.1;

    /** Buttons of driver control that were to drive the robot, and only made the gamepad buzz, because it didn't know where it was. */
    private void refusals() {
        float[] sure = table.column("sureToInches", 0);
        List<int[]> unknown = new ArrayList<>(), outside = new ArrayList<>();
        int before = -1;
        for (RunReport.Span s : run.spans) {
            if (!s.what.startsWith("teleport, ")) continue;
            boolean isOutside = Math.max(Math.abs(x[s.from]), Math.abs(y[s.from])) > Game.FIELD_WALL && sure[s.from] < NO_IDEA;
            if (!s.how.equals("nowhere to go") && !(isOutside && s.how.equals("no way"))) continue;
            if (before < 0 || time[s.from] - time[before] > PRESSES) (isOutside ? outside : unknown).add(new int[] {s.from, s.to});
            before = s.from;
        }
        String corner = "put it into the corner at the driver's left hand, its back against the driver's wall, and hold BACK for a second.";
        if (!unknown.isEmpty()) {
            add(Kind.BAD, unknown, "The robot was to drive by itself" + times(unknown) + ", but it did not know where it was", "Run an autonomous"
                    + " before that, or " + corner + " A camera that sees the HIVE can tell it, too, once the robot has driven around and turned a"
                    + " little.");
        }
        if (!outside.isEmpty()) {
            int first = outside.get(0)[0];
            add(Kind.BAD, outside, "The robot was to drive by itself" + times(outside) + say(", but it thought that it was outside of the field, at"
                    + " x = %.0f, y = %.0f", x[first], y[first]), "Somebody must have carried it since the last program. Then " + corner);
        }
    }

    /** A robot whose place may be off by more inches than that only guesses. */
    private static final double NO_IDEA = 100;

    private static String times(List<int[]> places) {
        return places.size() == 1 ? "" : " " + places.size() + " times";
    }

    private static boolean turns(RunReport.Span command) {
        return command.what.startsWith("turn to ") || command.what.startsWith("face ");
    }

    /** What says where the robot starts, and how large it is. */
    private static String startPose() {
        return Words.code("`startPose()`", "the block `lodestar.Auto.startAt`");
    }

    private static String size() {
        return Words.code("`size(length, width)`", "the block `lodestar.MyRobot.size`") + " in " + Words.robot();
    }

    private static String responsiveness(String number) {
        return Words.code("`tuning().responsiveness = " + number + ";`", number + " in the block `lodestar.MyRobot.responsiveness`");
    }

    private static String noRoom(String at) {
        return ", where its corners have no room. " + (at.equals("the wall")
                ? "If " + size() + " is right, it moves away from the wall as far as they need."
                : "Let it drive a little away from there first.");
    }

    /** What a robot finds out at a wall is worth a line from so many inches or degrees on. From so many inches on, somebody should look. */
    private static final double WAS_OFF = 1, WAS_FAR_OFF = 3;

    private static final Pattern WHAT_WAS_OFF = Pattern.compile("([0-9.]+) in and ([0-9.]+) degrees");

    /** What the robot found out at the walls of the field, or why it did not. */
    private void walls() {
        for (RunTable.Event e : table.events) {
            Matcher was = WHAT_WAS_OFF.matcher(e.what);
            if (!e.verb.equals("was off") || !was.matches()) continue;
            double inches = Double.parseDouble(was.group(1)), degrees = Double.parseDouble(was.group(2));
            int row = Math.min(e.row, last);
            if (inches < WAS_OFF && degrees < WAS_OFF) continue;
            String what = say("The wall showed that the robot was %.1f in and %.1f degrees off", inches, degrees);
            tell(inches > WAS_FAR_OFF ? Kind.LOOK : Kind.NOTE, row, row, what, null, "It has put that right. If the robot is off by as much"
                    + " every time, check " + startPose() + " and " + size() + ".");
        }
        for (RunReport.Span s : run.spans) {
            if (!s.lane.equals("drive")) continue;
            String trouble, advice;
            if (s.how.equals("refused") && RunReport.squaresUp(s)) {
                if (onlyFollowedSticks(s)) continue;
                trouble = "The robot did not look for a wall, because it did not know where it is";
                advice = "Say where it starts with " + startPose() + ", or let its camera see an AprilTag first.";
            } else if (s.how.equals("too far away")) {
                trouble = "The robot was more than two feet away from " + (s.what.contains("corner") ? "a corner" : "a wall");
                advice = "Drive closer first, such as with a path that ends there.";
            } else if (s.how.equals("no room")) {
                trouble = "The robot found no free place at the wall";
                advice = "Something of the field stands everywhere within four feet.";
            } else if (s.how.equals("blocked")) {
                trouble = "Something stopped the robot on its way to the wall";
                advice = "Another robot may have been there.";
            } else if (s.how.equals("no wall")) {
                trouble = "The robot drove on where the wall should be, and nothing held it";
                advice = "It was somewhere else than it thought, or " + size() + " is too large.";
            } else if (s.how.equals("not flat")) {
                trouble = "The robot did not lie flat against the wall";
                advice = "A ball may have been in between, or it was turned another way than it thought. If one of its sides is not flat,"
                        + " name the others, such as " + Words.code("`squareUp(180, 90)`", "\"back, left\"") + ".";
            } else {
                continue;
            }
            tell(run.byHand ? Kind.NOTE : Kind.LOOK, s.from, s.to, trouble, s.what, advice);
        }
    }

    private final Map<String, Finding> told = new HashMap<>();

    /** Something about a drive, or null. If the same drive had the same trouble before, that finding only gets one more place. */
    private void tell(Kind kind, int from, int to, String trouble, String drive, String advice) {
        String same = kind + trouble.replaceAll("[0-9]", "") + drive;
        Finding before = told.get(same);
        if (before != null) {
            before.places.add(new int[] {from, to});
            return;
        }
        List<int[]> places = new ArrayList<>();
        places.add(new int[] {from, to});
        add(kind, places, drive == null ? trouble : trouble + ": " + drive, advice);
        told.put(same, all.get(all.size() - 1));
    }

    /** What stood right beside the robot, such as "the wall", or null. */
    private String neighbor(int row) {
        if (Double.isNaN(table.length)) return null;
        return PathMaker.neighbor(Pose.of(x[row], y[row], heading[row]), table.length, table.width, run.obstacles);
    }

    /** The robot finds out how much grip the floor has whenever it takes off. Half of what it found was less than this. */
    private double usualGrip = 1;

    private void floor() {
        float[] grip = table.column("floorGrip");
        if (grip == null) return;
        float[] found = new float[table.rows];
        int n = 0;
        // It does not know before its first drive. After that, every drive counts for as long as it takes. A robot that
        // scrapes along a wall, or that lacks a wheel, is slow for other reasons.
        boolean knows = false;
        for (int i = start + 1; i <= last; i++) {
            if (grip[i] != grip[i - 1]) knows = neighbor(i) == null;
            if (knows && mode[i] == RunReport.PATH && !three[i]) found[n++] = grip[i];
        }
        if (n < 50 || lame) return;
        Arrays.sort(found, 0, n);
        usualGrip = found[n / 2];
        if (usualGrip > SLIPPERY || twist() != 0) return; // the light wheels of a twisted frame slip first on any floor
        if (lowestVolts() < WEAK) return; // with so little power it takes off slowly on any floor, and the battery gets its own word
        add(Kind.LOOK, start, last, say("This floor is slippery. It has only %.0f%% of the grip of the floor where the robot was"
                + " tuned", 100 * usualGrip), "Lodestar noticed and drives slower on it. If it is the same floor, clean the rollers of"
                + " the wheels and the tiles. If you compete on this one, run Auto Tune here.");
    }

    /**
     * Wheels that carry little weight slip first. The robot notices how that turns it.
     *
     * @return above 0 if those are the front left and the back right one, below 0 if they are the other two, and 0 if all is well
     */
    private double twist() {
        float[] twist = table.column("twist");
        // Auto Tune measures it more exactly than one run can, and a run on a slippery floor is less sure than others.
        double enough = (usualGrip > SLIPPERY ? 1.5 : 2) * DriveModel.TWISTED;
        if (twist == null || lost || Math.abs(twist[last]) < enough) return 0;
        // Something that holds a corner of the robot back makes it believe the same.
        return cornerHeld >= 0 && Math.abs(twist[cornerHeld]) < enough ? 0 : twist[last];
    }

    private void frame() {
        if (twist() == 0 || lame) return;
        String which = twist() > 0 ? "front left and back right" : "front right and back left";
        add(Kind.LOOK, start, last, "The " + which + " wheels carry less of the robot's weight than the other two. So it turns a little"
                + " by itself whenever it speeds up hard", "Lodestar steers against that, but it drives more exactly if you"
                + " mend it. Put the robot on a flat floor and slide a sheet of paper under each wheel. If it slides easily under these"
                + " two, the frame is twisted: loosen its screws, press all four wheels down, and tighten them again.");
    }

    // ---- Shaking -----------------------------------------------------------------------------------------

    private void shaking() {
        float[] turning = table.column("turnSpeed", 0);
        float[][] p = new float[4][];
        for (int i = 0; i < 4; i++) p[i] = table.column(RunReport.WHEELS[i], 0);
        float[][] speed = new float[3][table.rows], power = new float[3][table.rows];
        for (int i = start; i <= last; i++) {
            speed[0][i] = vx[i];
            speed[1][i] = vy[i];
            speed[2][i] = (float) (8 * Math.toRadians(turning[i])); // at the corners of the robot
            power[0][i] = (p[0][i] + p[1][i] + p[2][i] + p[3][i]) / 4;
            power[1][i] = (-p[0][i] + p[1][i] + p[2][i] - p[3][i]) / 4;
            power[2][i] = (-p[0][i] + p[1][i] - p[2][i] + p[3][i]) / 4;
        }
        double total = 0, sum = 0, times = 0;
        for (double t = time[start]; t + 0.5 < time[last]; t += 0.25) {
            int a = rowAt(t), b = rowAt(t + 0.5), later = rowAt(t + 1);
            boolean sticks = mode[a] == RunReport.IDLE || mode[b] == RunReport.IDLE || mode[later] == RunReport.IDLE;
            Swing worst = standsStill(a, b) ? Swing.standing(time, speed, power, a, b) : null;
            if (worst != null && run.byHand && worst.often < BY_HAND) worst = null;
            for (int k = 0; k < 3; k++) {
                Swing quick = Swing.of(time, speed[k], a, b, 4, 16);
                // One that is slower than this looks like speeding up and braking.
                if (quick != null && quick.often > (sticks || run.byHand ? BY_HAND : 6) && quick.share > 0.4 && quick.isWorseThan(worst)
                        && Swing.of(time, power[k], a, b, quick.often, quick.often).size > SHAKES_POWER) worst = quick;
                // Sideways and in turning, a robot also swings slowly. Curves do that to it, too, but with far less power.
                Swing slow = k == 0 || sticks || run.byHand || t + 1 > time[last] ? null : Swing.of(time, speed[k], a, later, 2, 8);
                if (slow == null || slow.share < 0.5 || !slow.isWorseThan(worst)
                        || Swing.of(time, power[k], a, later, slow.often, slow.often).size < 2 * SHAKES_POWER) continue;
                worst = slow;
                b = later;
            }
            if (worst == null) continue;
            sum += worst.often * worst.size;
            times += worst.size;
            int[] latest = latest(shakes);
            total += Math.max(0, time[b] - (latest == null ? time[a] : Math.max(time[a], time[latest[1]])));
            if (latest != null && time[a] - time[latest[1]] < 1) latest[1] = Math.max(b, latest[1]);
            else shakes.add(new int[] {a, b});
        }
        if (total < SHAKES_FOR || total * sum / times < 4) { // once or twice back and forth can have many reasons
            shakes.clear();
            return;
        }
        String what = say("The robot shook for %.1f s, about %.0f times a second", total, sum / times);
        if (usualGrip < SLIPPERY) {
            add(Kind.LOOK, shakes, what, "Its wheels slip on this floor. Run Auto Tune here. If it still shakes, lower"
                    + " **Responsiveness**.");
        } else {
            String calmed = calmed();
            add(Kind.BAD, shakes, what, (calmed == null ? "Lower **Responsiveness** on the dashboard step by step, to 0.7 for example,"
                    + " until it stops. Then write the number in " + Words.robotAsCode() + ": " + responsiveness("0.7") + "."
                    : "Lodestar noticed, and it corrected itself more gently after that. Write it in " + Words.robotAsCode()
                    + ", and it does so from the start: " + responsiveness(calmed) + ".") + " A loose wheel can be the reason, too.");
        }
    }

    /** How firmly the robot still corrected itself after it began to shake, or null if it was as firm as always. */
    private String calmed() {
        float[] firm = table.column("responsiveness");
        if (firm == null) return null;
        double least = firm[start];
        for (int i = start; i <= last; i++) least = Math.min(least, firm[i]);
        return least > 0.9 * firm[start] ? null : say("%.1f", Math.max(0.1, least));
    }

    /** Motors that react later than Auto Tune has measured. The robot notices that while it drives, but not before. */
    private void reaction() {
        float[] reacts = table.column("reactionMs");
        if (reacts == null || lame || lost || usualGrip < SLIPPERY || twist() != 0 || reacts[last] - reacts[start] < LATE) return;
        add(Kind.LOOK, start, last, say("The drive motors reacted after about %.0f ms. In Auto Tune it was %.0f ms", reacts[last],
                reacts[start]), "Lodestar notices that while it drives, but it begins every run less exactly. Run Auto Tune again.");
    }

    /** True if the robot has been where it should stay for half a second already. */
    private boolean standsStill(int from, int to) {
        float[] tx = table.column("targetX", 0), ty = table.column("targetY", 0), turned = table.column("headingError", 0);
        for (int i = Math.max(start, rowAt(time[from] - 0.5)); i <= to; i++) {
            if (!holds(i) || Math.abs(off[i]) > OFF || Math.abs(turned[i]) > 5) return false;
            if (Math.hypot(tx[i] - tx[to], ty[i] - ty[to]) > 0.01) return false;
        }
        return true;
    }

    /** Something that swings back and forth: how strongly, how often in a second, and its share of all that happens then. */
    static final class Swing {
        final double size, often, share;

        private Swing(double size, double often, double share) {
            this.size = size;
            this.often = often;
            this.share = share;
        }

        private boolean isWorseThan(Swing other) {
            return size > SHAKES && (other == null || size > other.size);
        }

        /** How much a robot moves that should stand still. Null if it is quiet, or if something else moves it. */
        static Swing standing(float[] time, float[][] speed, float[][] power, int from, int to) {
            double moves = 0, pushes = 0;
            int most = 0, turns = 0;
            double[] each = new double[3];
            for (int k = 0; k < 3; k++) {
                for (int i = from; i < to; i++) {
                    each[k] += speed[k][i] * speed[k][i] / (to - from);
                    pushes += power[k][i] * power[k][i] / (to - from);
                }
                moves += each[k];
                if (each[k] > each[most]) most = k;
            }
            if (Math.sqrt(moves) < RESTLESS || Math.sqrt(pushes) < RESTLESS_POWER) return null;
            for (int i = from + 1; i < to; i++) if (speed[most][i] * speed[most][i - 1] < 0) turns++;
            return turns < 2 ? null : new Swing(Math.sqrt(2 * moves), turns / 2.0 / (time[to] - time[from]), 1);
        }

        /**
         * Finds the swing that explains most of what happens in some rows, after slow changes are taken out. Null if there
         * are too few.
         *
         * @param low look for this many swings a second and more
         */
        static Swing of(float[] time, float[] values, int from, int to, double low, double high) {
            int n = to - from;
            if (n < 15) return null;
            double middle = (time[from] + time[to - 1]) / 2, half = Math.max(1e-6, (time[to - 1] - time[from]) / 2);
            // Slow changes are a curve of the third degree. These four are at right angles to each other.
            double[][] slow = new double[4][n];
            for (int k = 0; k < 4; k++) {
                for (int i = 0; i < n; i++) slow[k][i] = Math.pow((time[from + i] - middle) / half, k);
                flatten(slow[k], slow, k);
                double size = Math.sqrt(dot(slow[k], slow[k]));
                for (int i = 0; i < n; i++) slow[k][i] /= size;
            }
            double[] v = new double[n], c = new double[n], s = new double[n];
            for (int i = 0; i < n; i++) v[i] = values[from + i];
            flatten(v, slow, 4);
            double all = Math.max(1e-12, dot(v, v)), size = 0, often = low, share = 0;
            for (double f = low; f <= high; f += 0.5) {
                for (int i = 0; i < n; i++) {
                    double angle = 2 * Math.PI * f * (time[from + i] - middle);
                    c[i] = Math.cos(angle);
                    s[i] = Math.sin(angle);
                }
                flatten(c, slow, 4);
                flatten(s, slow, 4);
                double cc = dot(c, c), ss = dot(s, s), cs = dot(c, s), vc = dot(v, c), vs = dot(v, s), d = cc * ss - cs * cs;
                if (d < 1e-9) continue;
                double a = (vc * ss - vs * cs) / d, b = (vs * cc - vc * cs) / d, its = (a * vc + b * vs) / all;
                if (its <= share) continue;
                share = its;
                size = Math.hypot(a, b);
                often = f;
            }
            return new Swing(size, often, share);
        }

        private static void flatten(double[] v, double[][] slow, int count) {
            for (int k = 0; k < count; k++) {
                double part = dot(v, slow[k]);
                for (int i = 0; i < v.length; i++) v[i] -= part * slow[k][i];
            }
        }

        private static double dot(double[] a, double[] b) {
            double sum = 0;
            for (int i = 0; i < a.length; i++) sum += a[i] * b[i];
            return sum;
        }
    }

    // ---- Commands and mechanisms ---------------------------------------------------------------------------

    private static final String[] WHEELS = {"front left", "front right", "back left", "back right"};

    /** What the robot itself has said about its drive motors. */
    private final List<RunTable.Event> aboutMotors = new ArrayList<>();

    /** In how much of its driving each motor was dead. */
    private final double[] without = new double[4];

    /** Motors that the robot had to do without. */
    private void motors() {
        float[] dead = table.column("motorDead", 0);
        int drives = 1;
        for (int i = start; i <= last; i++) {
            if (Math.hypot(vx[i], vy[i]) < 4) continue;
            drives++;
            if (dead[i] > 0) without[(int) dead[i] - 1]++;
        }
        for (int k = 0; k < 4; k++) {
            without[k] /= drives;
            List<int[]> places = new ArrayList<>();
            double longest = 0;
            for (int i = start; i <= last; i++) {
                if (dead[i] != k + 1) continue;
                int from = i;
                while (i < last && dead[i + 1] == k + 1) i++;
                places.add(new int[] {from, i});
                longest = Math.max(longest, time[i] - time[from]);
                // It takes a moment until the robot notices that a motor does nothing, and once it works again, to be back on its path.
                Arrays.fill(three, Math.max(start, rowAt(time[from] - 1)), Math.min(last, rowAt(time[i] + 1)) + 1, true);
            }
            if (places.isEmpty()) continue;
            lost = true;
            String motor = "The " + WHEELS[k] + " drive motor";
            for (RunTable.Event e : table.events) {
                if (!e.verb.equals("warning") || !e.what.startsWith(motor)) continue;
                aboutMotors.add(e);
                int name = e.what.indexOf(" does nothing");
                if (name > 0) motor = e.what.substring(0, name); // with its name in the configuration
            }
            boolean again = places.get(places.size() - 1)[1] < last;
            add(Kind.BAD, places, motor + say(" did nothing for %.1f s", longest) + (places.size() == 1 ? ""
                    : say(", and %d times in all", places.size())) + ". The robot drove with the other three", "Check both ends of its"
                    + " cable, and the set screws of the wheel and the gears." + (again ? " It worked again after that, so a plug is"
                    + " loose. Secure it with a zip tie or tape." : ""));
        }
    }

    private void wheels() {
        // Leave out the moments in which something else pushed the robot, too.
        boolean[] free = new boolean[table.rows];
        for (int i = start; i <= last; i++) free[i] = !three[i] && Math.abs(off(i)) < 1 && neighbor(i) == null;
        for (int[] hit : hits) Arrays.fill(free, hit[0], Math.min(last, hit[1]) + 1, false);
        for (RunReport.Span s : run.spans) if (RunReport.squaresUp(s)) Arrays.fill(free, s.from, Math.min(last, s.to) + 1, false);
        WheelCheck.Strengths found = WheelCheck.strengths(table, start, last, free);
        if (found == null) return;
        int weakest = found.weakest();
        double share = found.share(weakest);
        // In a twisted frame, one of the two light wheels may be the weakest. Then nothing is wrong with it.
        boolean isLight = share > 0.35 && (weakest == 0 || weakest == 3 ? twist() > 0 : twist() < 0);
        lame = found.isWeak(weakest) && !isLight; // else it can be chance
        WheelCheck.Strengths rest = lame ? found.withoutWhatHeld(weakest) : null;
        if (rest != null) {
            isHeld(rest.heldAt, weakest);
            found = rest;
            lame = false;
        }
        pushes = found.of.clone();
        for (int k = 0; k < 4; k++) pushes[k] *= 1 - without[k];
        if (!lame || without[weakest] > 0) return; // the robot has noticed that itself
        String wheel = "The " + WHEELS[weakest] + " wheel ";
        String pushed = share < 0.2 ? "did not push" : say("pushed only %.0f%% as hard as the others", 100 * share);
        add(share < 0.35 ? Kind.BAD : Kind.LOOK, start, last, wheel + pushed, "Its motor was told to. Check both ends of its cable,"
                + " the set screws of the wheel and the gears, and whether enough of the robot's weight is on it.");
    }

    /** At this time, something held the robot back at one of its corners. The fit would take that for a weak wheel there. */
    private void isHeld(double when, int wheel) {
        int row = rowAt(when);
        double ahead = (Double.isNaN(table.length) ? 16 : table.length) / (wheel < 2 ? 2 : -2);
        double left = (Double.isNaN(table.width) ? 15 : table.width) / (wheel % 2 == 0 ? 2 : -2);
        double c = Math.cos(Math.toRadians(heading[row])), s = Math.sin(Math.toRadians(heading[row]));
        cornerHeld = row;
        add(run.byHand ? Kind.NOTE : Kind.LOOK, row, row, say("Something held the robot back at its %s corner, near x = %.0f, y = %.0f", WHEELS[wheel],
                x[row] + ahead * c - left * s, y[row] + ahead * s + left * c), "It pushed something along there, or scraped past it. If nothing was"
                + " there, look at that wheel: its set screws and gears, and what it may have driven over.");
    }

    /** Waits that ended only because of their time limit. */
    private void waiting() {
        Map<String, List<RunReport.Span>> late = new LinkedHashMap<>();
        for (RunReport.Span s : run.spans) {
            if (!s.how.equals("time up") || !(s.lane.isEmpty() || s.lane.equals("steps"))) continue;
            List<RunReport.Span> same = late.get(s.what);
            if (same == null) late.put(s.what, same = new ArrayList<>());
            same.add(s);
        }
        for (Map.Entry<String, List<RunReport.Span>> each : late.entrySet()) {
            List<int[]> places = new ArrayList<>();
            StringBuilder also = new StringBuilder();
            double longest = 0;
            for (RunReport.Span s : each.getValue()) {
                places.add(new int[] {s.from, s.to});
                longest = Math.max(longest, time[s.to] - time[s.from]);
                int then = Math.max(s.from, s.to - 1); // in its last row the next command may have begun
                for (RunTable.Part p : table.parts) {
                    if (p.ready == null || p.ready[then] == 1 || Float.isNaN(p.goal[then]) || p.goal[then] == 0) continue;
                    if (also.indexOf(p.name + " was") >= 0) continue;
                    also.append(say(" %s was at %s then, and its goal was %s.", p.name, plain(p.value[then]),
                            plain(p.goal[then]) + unit(p)));
                }
            }
            String what = "\"" + each.getKey() + "\" ended " + (places.size() == 1 ? say("after %.1f s", longest)
                    : say("%d times", places.size())) + " only because its time was up";
            add(also.length() > 0 ? Kind.LOOK : Kind.NOTE, places, what, "What it waited for did not happen in time." + also
                    + (each.getKey().equals("wait until") ? " Give each wait a name to tell them apart:"
                    + " `waitUntil(...).named(\"ball is in\")`." : ""));
        }
    }

    private static String unit(RunTable.Part p) {
        if (p.kind.equals("arm") || p.kind.equals("turret")) return " degrees";
        return p.kind.equals("wheel") ? " RPM" : p.kind.equals("lift") ? " in" : "";
    }

    /** A number the way people write it, such as 3150, 12.4 or 0.55. */
    private static String plain(double value) {
        double size = Math.abs(value);
        return say(size >= 100 ? "%.0f" : size >= 2 ? "%.1f" : "%.2f", value);
    }

    private void mechanisms() {
        for (RunTable.Part p : table.parts) {
            if (p.value == null || p.goal == null || p.power == null) continue;
            double low = Double.MAX_VALUE, high = -Double.MAX_VALUE;
            for (int i = start; i <= last; i++) {
                for (float v : new float[] {p.value[i], p.goal[i]}) {
                    if (Float.isNaN(v)) continue;
                    low = Math.min(low, v);
                    high = Math.max(high, v);
                }
            }
            double range = high - low;
            if (range <= 0) continue;
            if (!p.kind.equals("wheel") && swings(p)) continue; // a wheel gives a push for each ball that it launches
            for (int i = start; i <= last; i++) {
                if (Float.isNaN(p.goal[i])) continue;
                int from = i;
                while (i < last && Math.abs(p.goal[i + 1] - p.goal[from]) < 0.002 * range) i++;
                arrives(p, from, i, range);
            }
        }
    }

    /** True if its motor kept changing between forward and backward. To go somewhere and stop there, two changes are enough. */
    private boolean swings(RunTable.Part p) {
        List<int[]> places = new ArrayList<>();
        double seconds = 0, changes = 0;
        int first = start, latest = start, count = 0, peak = start;
        boolean up = true;
        for (int i = start; i <= last; i++) {
            boolean brakes = p.power[i] == 0; // to slow down gently, a motor brakes and coasts in turns
            if (!brakes && (up ? p.power[i] >= p.power[peak] : p.power[i] <= p.power[peak])) peak = i;
            boolean turned = !brakes && Math.abs(p.power[i] - p.power[peak]) > SWINGS_POWER && !Float.isNaN(p.goal[i]);
            if (turned) {
                if (count == 0) first = peak;
                latest = peak;
                count++;
                peak = i;
                up = !up;
            }
            if (time[i] - time[latest] < 0.3 && i < last) continue;
            if (count >= SWINGS) {
                places.add(new int[] {first, latest});
                seconds += time[latest] - time[first];
                changes += count - 1;
            }
            count = 0;
            latest = i;
        }
        if (places.isEmpty()) return false;
        add(Kind.BAD, places, say("%s shook for %.1f s: its motor went back and forth about %.0f times a second", p.name, seconds,
                changes / 2 / seconds), "Run \"Lodestar 5: Tune Mechanisms\" for it, also when its weight or its gears have changed since"
                + " the last time." + Words.code(" If `Robot.java` gives it a `stiffness(...)`, use a smaller number.", ""));
        return true;
    }

    /** Checks one time that a mechanism had to go somewhere and stay there. */
    private void arrives(RunTable.Part p, int from, int to, double range) {
        double goal = p.goal[from];
        boolean wheel = p.kind.equals("wheel");
        if (goal == 0 && (wheel || p.power[to] == 0) || isNear(outages, from, to, 0)) return; // switched off, or its hub may be to blame
        int closest = from, moved = from;
        for (int i = from; i <= to; i++) {
            if (Math.abs(p.value[i] - goal) < Math.abs(p.value[closest] - goal)) closest = i;
            boolean moves = wheel ? Math.abs(p.value[i]) > 0.2 * Math.abs(goal)
                    : Math.abs(p.value[i] - p.value[moved]) > 0.02 * range;
            if (moves || Math.abs(p.power[i]) < 0.4 || Math.abs(p.value[i] - goal) < 0.05 * range) moved = i;
            if (time[i] - time[moved] < 0.8) continue;
            double percent = 100 * Math.abs(p.power[i]);
            if (wheel) {
                add(Kind.BAD, moved, i, say("%s got %.0f%% power and hardly turned", p.name, percent), "Check both ends of its"
                        + " motor's cable, its encoder cable, and that it turns freely by hand.");
            } else {
                add(Kind.BAD, moved, i, say("%s pushed with %.0f%% of its power and did not move, at %s of %s", p.name, percent,
                        plain(p.value[i]), plain(goal) + unit(p)), "Something blocks it, or its encoder does not count. Motors that"
                        + " push without moving get hot quickly.");
            }
            return;
        }
        boolean arrived = false;
        for (int i = from; i <= to && !arrived; i++) {
            arrived = p.ready != null ? p.ready[i] == 1 : Math.abs(p.value[i] - goal) < 0.03 * range;
        }
        if (arrived || time[to] - time[from] < 2) return;
        double power = 0;
        for (int i = from; i <= to; i++) power += Math.abs(p.power[i]) / (to - from + 1);
        add(Kind.LOOK, from, to, say("%s did not get to %s in %.1f s. The closest was %s", p.name, plain(goal) + unit(p),
                time[to] - time[from], plain(p.value[closest])), power > 0.9 ? "Its motor already gave all it has. The goal is too far"
                + " for it, or the battery is low." : "Run \"Lodestar 5: Tune Mechanisms\" for it.");
    }

    /** Whether the robot did its part, so that all balls can fly the same way. */
    private void launches() {
        launches = new RunLaunches(table, start, last, outages);
        RunTable.Part wheel = launches.wheel;
        List<RunLaunches.Ball> balls = launches.balls();
        int n = balls.size();
        if (n == 0) return;
        List<int[]> wrong = new ArrayList<>();
        RunLaunches.Ball worst = null;
        float[] turning = table.column("turnSpeed", 0);
        double most = 0, moved = 0, turned = 0;
        boolean same = true;
        for (RunLaunches.Ball b : balls) {
            double off = Math.abs(b.rpm - b.goal);
            same &= off < SAME_SPEED * b.goal && Math.hypot(vx[b.row], vy[b.row]) < STANDS && Math.abs(turning[b.row]) < STANDS_STRAIGHT;
            most = Math.max(most, off);
            if (off < WRONG_SPEED * b.goal || wheel.ready != null && wheel.ready[b.row] == 1) continue;
            wrong.add(new int[] {b.row, b.to});
            if (worst == null || off > Math.abs(worst.rpm - worst.goal)) worst = b;
        }
        for (List<RunLaunches.Ball> set : launches.sets) {
            int first = set.get(0).row;
            for (RunLaunches.Ball b : set) {
                moved = Math.max(moved, Math.hypot(x[b.row] - x[first], y[b.row] - y[first]));
                turned = Math.max(turned, Math.abs(RunReport.turn(heading[b.row] - heading[first])));
            }
        }
        if (!wrong.isEmpty()) {
            String which = n == 1 ? "The ball" : wrong.size() == n ? "All " + n + " balls" : wrong.size() + " of " + n + " balls";
            add(Kind.LOOK, wrong, which + say(" left while %s was not at its speed. The furthest off was %.0f RPM instead of %.0f", wheel.name,
                    worst.rpm, worst.goal), "Such a ball lands too short or too far. " + Words.code("Let each one wait for `launcher.ready()`",
                    "Let each one wait until the block `lodestar.Mechanisms.isReady` says true") + ", or feed them more slowly.");
        } else if (n >= MANY_BALLS && same && moved < SAME_PLACE && turned < SAME_HEADING) {
            add(Kind.NOTE, balls.get(0).row, balls.get(n - 1).to, say("All %d balls left with %s within %.0f RPM of its speed, and the robot stood"
                    + " still", n, wheel.name, Math.ceil(most)), "If they don't all fly the same way, the reason is somewhere else: the balls"
                    + " themselves, how firmly the launcher squeezes them, or a wheel that is dirty or slips on its shaft.");
        }
    }

    private void unfinished() {
        RunReport.Span plan = run.plan();
        if (run.byHand || (plan == null ? !table.events.isEmpty() : plan.how.equals("done"))) return;
        // What it was doing in the end. A drive says the most, and what goes on forever does not matter.
        RunReport.Span left = null;
        for (RunReport.Span s : run.spans) {
            if (s == plan || s.to < last - 1 || !(s.how.equals("stopped") || s.how.equals("running"))) continue;
            if (s.lane.equals("steps") || s.what.equals("hold position") || RunReport.isGamepad(s.lane)) continue;
            if (left == null || s.lane.equals("drive") || s.lane.isEmpty() && !left.lane.equals("drive")) left = s;
        }
        if (left == null && plan == null) return;
        double seconds = time[last] - time[start];
        boolean over = seconds > 29 && seconds < 32;
        String what = over ? "The 30 seconds were over before the program was done"
                : say("The program was stopped after %.1f s, before it was done", seconds);
        add(over ? Kind.LOOK : Kind.NOTE, left == null ? last : left.from, last, what,
                left == null ? "" : "This was not finished: " + left.what + ".");
    }

    private void warnings() {
        for (RunTable.Event e : table.events) {
            if (!e.verb.equals("warning")) continue;
            if (aboutOdometry.contains(e) || aboutMotors.contains(e) || e.lane.startsWith("hub ")) continue; // that is told
            if (knowsNow(e.what)) continue;
            int row = Math.min(e.row, last), point = e.what.indexOf(". ");
            String first = point < 0 ? e.what : e.what.substring(0, point);
            if (first.endsWith(".")) first = first.substring(0, first.length() - 1);
            boolean bad = e.what.contains(ONLY_STICKS) || e.what.startsWith(CRASHED);
            add(bad ? Kind.BAD : Kind.LOOK, row, row, first, point < 0 ? "" : e.what.substring(point + 2));
        }
    }

    /** True if the robot said that it doesn't know a camera yet, and has found that later. */
    private boolean knowsNow(String what) {
        for (String name : camerasFound) if (what.startsWith("The robot doesn't know yet") && what.contains("'" + name + "'")) return true;
        return false;
    }

    private final List<String> camerasFound = new ArrayList<>();

    private static final Pattern FOUND = Pattern.compile("'(.*)' CameraMount\\.at\\(([-0-9.]+), ([-0-9.]+), ([-0-9.]+)\\)\\.yawLeft\\(([-0-9.]+)\\)"
            + "\\.pitchUp\\(([-0-9.]+)\\)\\.rollClockwise\\(([-0-9.]+)\\).*, to ([0-9.]+) in and ([0-9.]+) degrees");

    /**
     * When the robot itself has found one of its cameras, or noticed that one of them no longer sits where it was. It gets better at finding it while it
     * drives, so what it found last counts.
     */
    private void cameras() {
        Map<String, Finding> found = new LinkedHashMap<>();
        for (RunTable.Event e : table.events) {
            if (e.verb.equals("camera moved")) {
                int row = Math.min(e.row, last);
                add(Kind.LOOK, row, row, "The camera " + e.what.replace('\'', '"') + " no longer sits where it was",
                        "Somebody has moved or turned it since the robot has found out where it sits, or it is loose. From here on, the robot did not use it"
                                + " until it had found that out again. Screw it on so that it can't turn.");
            }
            Matcher m = FOUND.matcher(e.what);
            if (!e.verb.equals("camera found") || !m.matches()) continue;
            double[] n = new double[9];
            for (int i = 2; i <= 9; i++) n[i - 1] = Double.parseDouble(m.group(i));
            Finding before = found.get(m.group(1));
            List<int[]> places = before == null ? new ArrayList<>() : before.places;
            places.add(new int[] {Math.min(e.row, last), Math.min(e.row, last)});
            found.put(m.group(1), new Finding(Kind.NOTE, places, "The robot has found out by itself where \""
                    + m.group(1) + "\" sits", CameraCalibrator.describe(new CameraMount(n[1], n[2], n[3], n[4], n[5], n[6]))
                    + say(" It knows that to about %.1f in and %.1f degrees, and keeps it for all programs.", n[7], n[8])));
        }
        all.addAll(found.values());
        camerasFound.addAll(found.keySet());
    }

    /** Why the robot stopped for a moment, if it tried its wheels and found nothing. */
    private void tries() {
        List<int[]> places = new ArrayList<>();
        double took = 0;
        for (int[] t : tests) {
            boolean found = false;
            for (RunTable.Event e : table.events) {
                found |= e.verb.equals("warning") && e.row >= t[0] && time[Math.min(e.row, last)] < time[t[1]] + SAID_AFTER;
            }
            if (found) continue;
            places.add(t);
            took += time[t[1]] - time[t[0]];
        }
        if (places.isEmpty()) return;
        add(Kind.NOTE, places, say("The robot stopped for %.1f s to find out whether its cables are mixed up. They are not", took),
                "It does that when it goes somewhere else than its motors push it. Something may have held it, or its wheels slipped.");
    }

    // ---- The hub and the battery ---------------------------------------------------------------------------

    private void loops() {
        int n = last - start;
        if (n < 20) return;
        float[] took = new float[n];
        int longest = start + 1, many = 0;
        for (int i = start + 1; i <= last; i++) {
            took[i - start - 1] = time[i] - time[i - 1];
            if (isNear(outages, i, i, 0)) continue; // it waited for a hub
            if (time[i] - time[i - 1] > SLOW_LOOP) many++;
            if (time[i] - time[i - 1] > time[longest] - time[longest - 1]) longest = i;
        }
        Arrays.sort(took);
        double usual = took[n / 2], worst = time[longest] - time[longest - 1];
        if (usual > SLOW_LOOPS) {
            add(Kind.LOOK, start, last, say("Only %.0f loops a second", 1 / usual), "A robot is more exact with 50 or more. "
                    + blame(start + 1, last));
        } else if (many > 2 || worst > VERY_SLOW) {
            String what = many == 1 ? say("One loop took %.0f ms", 1000 * worst)
                    : say("%d loops took longer than %.0f ms, the longest %.0f ms", many, 1000 * SLOW_LOOP, 1000 * worst);
            add(worst > VERY_SLOW ? Kind.BAD : Kind.LOOK, longest - 1, longest, what,
                    "The robot cannot steer during such a loop. " + blame(longest, longest));
        }
    }

    /** Says what took the most time in these loops. */
    private String blame(int from, int to) {
        String[] names = {"commandsMs", "mechanismsMs", "motorsMs", "sensorsMs"};
        String[] who = {
            "Most of the time went into the commands. Code in a command or a button must not wait: use `waitSeconds(...)`"
                    + " instead of `sleep(...)`.",
            "Most of the time went into the mechanisms. Their code must not wait or sleep.",
            "Most of the time went into the drive motors. The hub was busy.",
            "Most of the time went into reading the sensors. A cable may be loose, or the hub was busy.",
            Words.code("Most of the time went into code outside of the commands, such as `everyLoop()`, `show(...)` or telemetry.",
                    "Most of the time went into other blocks of the program.")};
        double[] spent = new double[5];
        for (int i = from; i <= to; i++) {
            double rest = 1000 * (time[i] - time[i - 1]);
            for (int k = 0; k < 4; k++) {
                float[] part = table.column(names[k]);
                if (part == null) return "";
                double its = part[k == 3 ? i : i - 1]; // a row is written before the next loop reads the sensors
                spent[k] += its;
                rest -= its;
            }
            spent[4] += Math.max(0, rest);
        }
        int most = 0;
        for (int k = 1; k < 5; k++) if (spent[k] > spent[most]) most = k;
        return who[most];
    }

    /** The row where the battery was weakest, as the average with the four rows before it. One reading alone may be wrong. */
    private int weakest() {
        float[] volts = table.column("volts");
        double sum = 0, lowest = Double.MAX_VALUE;
        int at = start;
        for (int i = 0; i <= last; i++) {
            sum += volts[i] - (i >= 5 ? volts[i - 5] : 0);
            if (i < start + 5 || sum / 5 >= lowest) continue;
            lowest = sum / 5;
            at = i;
        }
        return at;
    }

    private double lowestVolts() {
        float[] volts = table.column("volts");
        int at = weakest();
        if (at < start + 5) return Double.MAX_VALUE; // the run is too short for that
        double sum = 0;
        for (int i = at - 4; i <= at; i++) sum += volts[i];
        return sum / 5;
    }

    private void battery() {
        float[] volts = table.column("volts");
        double full = 0, lowest = lowestVolts();
        int at = weakest();
        for (int i = 0; i <= Math.min(last, start + 5); i++) full = Math.max(full, volts[i]);
        double ohms = table.column("batteryOhms", 0)[last];
        if (ohms > WORN) {
            add(Kind.LOOK, at, at, say("The battery fell from %.1f to %.1f V, further than a good one", full, lowest), say("It and its wires"
                    + " have %.2f ohms inside, and good ones have about 0.1. That makes the robot slower%s. Charge it, and look at this again."
                    + " If nothing changes, the battery is worn out. If your others fall as far, a plug or the switch between the battery"
                    + " and the hub is bad.", ohms, lowest < WEAK ? ", and at 9 V or less the hub may shut down in the middle of a match" : ""));
        } else if (lowest < WEAK) {
            add(Kind.LOOK, at, at, say("The battery fell to %.1f V", lowest), "At 9 V or less the hub may shut down in the middle"
                    + " of a match. Charge the battery, or use another one. An old one falls that far even when it is full.");
        } else if (full < EMPTY) {
            add(Kind.LOOK, 0, start, say("The battery had only %.1f V before the robot moved", full),
                    "The robot is slower with it. Charge it.");
        }
    }
}
