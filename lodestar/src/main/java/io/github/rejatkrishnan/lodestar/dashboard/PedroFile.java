package io.github.rejatkrishnan.lodestar.dashboard;

import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.HashMap;
import java.util.HashSet;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Turns a file of Pedro Pathing's visualizer (.pp) into the code of Lodestar paths. They are the same curves in the same places, and the
 * robot faces the same way at the end of each one.
 *
 * <p>Pedro's robot stops after every line of the file, so each one becomes a path. Lines that are in a group become one path together.
 */
final class PedroFile {
    /** Pedro measures from a corner of the field, this library from its middle. */
    private static final double MIDDLE = 70.75;

    /** A line that is shorter than this many inches leads nowhere. Teams write such lines to turn on the spot. */
    private static final double NOWHERE = 0.01;

    /** Pedro's robot turns at once where a heading begins that is further off than this, in degrees. */
    private static final double JUMP = 5;

    private static final int STEPS = 200;
    private static final String BREAK = "\n        ";
    private static final String KEEP = ".keepHeading()";

    /** Words that mean something else in Java, or in the blocks that use these names. */
    private static final Set<String> OTHER_MEANING = new HashSet<>(Arrays.asList(("abstract assert boolean break byte case catch char class "
            + "const continue default do double else enum extends false final finally float for goto if implements import instanceof int "
            + "interface long math native new null package path pose private protected public return robot short static strictfp super switch "
            + "synchronized this throw throws transient true try vec2 void volatile while").split(" ")));

    /** Classes that an autonomous uses, so that it can't have such a name itself. */
    private static final Set<String> CLASSES = new HashSet<>(Arrays.asList("Autonomous", "Command", "LodestarAuto", "Object", "Override",
            "Path", "Pose", "Robot", "String", "Vec2"));

    private static final Pattern DECLARED = Pattern.compile("([A-Za-z_]\\w*)\\s*(?:=(?!=)|;)");

    private static final class Wait {
        final double seconds;
        final String name;

        Wait(double seconds, String name) {
            this.seconds = seconds;
            this.name = plain(name);
        }
    }

    /** How the robot faces from one share of a line, or of a group, to another. */
    private static final class Rule {
        double from, to = 1;
        String type = "tangential";
        double start, end; // headings
        boolean reversed, goesOn;
        Vec2 point = new Vec2(MIDDLE, -MIDDLE);
    }

    /** Lines that the robot drives as one path, with one rule for its heading. */
    private static final class Group {
        List<Rule> rules;
        double length;
    }

    /** One line of the file. All places and headings are as this library counts them. */
    private static final class Line {
        final Vec2[] points; // its start, what it bends toward, and its end
        final double[] inches = new double[STEPS + 1]; // so much of it lies before evenly spaced parameters
        final List<Rule> rules;
        final Group group; // the one that says how the robot faces, or null
        final double length, inGroup; // in inches, and where in its group it begins
        final List<Wait> before = new ArrayList<>(), after = new ArrayList<>();

        Line(Vec2[] points, List<Rule> rules, Group group) {
            this.points = points;
            this.rules = rules;
            this.group = group;
            for (int i = 1; i <= STEPS; i++) {
                Vec2 a = at(points, (i - 1.0) / STEPS), b = at(points, (double) i / STEPS);
                inches[i] = inches[i - 1] + a.distanceTo(b);
            }
            length = inches[STEPS];
            inGroup = group == null ? 0 : group.length;
            if (group != null) group.length += length;
        }

        /** Where on the curve this share of its length is over. */
        double parameterAt(double share) {
            double target = share * length;
            int i = 0;
            while (i < STEPS - 1 && inches[i + 1] < target) i++;
            double step = inches[i + 1] - inches[i];
            return (i + (step > 0 ? Math.max(0, Math.min(1, (target - inches[i]) / step)) : 0)) / STEPS;
        }
    }

    private static final class Route {
        final String name;
        final List<Line> lines = new ArrayList<>();

        Route(String name) {
            this.name = name;
        }
    }

    /** A path, ready to be put into a program. */
    private static final class Written {
        String name, code;
        final List<String> comments = new ArrayList<>();
    }

    private final Set<String> taken = new HashSet<>();
    private final List<Route> routes = new ArrayList<>();
    private final Map<String, Line> lines = new HashMap<>(); // by their ids
    private final List<Written> written = new ArrayList<>();
    private final List<String> steps = new ArrayList<>(), remarks = new ArrayList<>();
    private Vec2 cursor;
    private double facing, facesFirst;
    private String previous; // the path that ends where the robot is now, or null

    private PedroFile() {}

    /**
     * What the page needs to add these paths to a program.
     *
     * @param text what is in the file
     * @param name how the file is called
     * @param code the program that the paths are for, or ""
     * @throws IllegalArgumentException if this is no such file
     */
    static String read(String text, String name, String code) {
        PedroFile file = new PedroFile();
        Matcher m = DECLARED.matcher(code);
        while (m.find()) file.taken.add(m.group(1).toLowerCase(Locale.US));
        file.convert(map(JsonReader.read(text)));
        Json j = new Json().open().key("paths").openList();
        for (Written w : file.written) {
            j.open().key("name").text(w.name).key("code").text(w.code).key("comment").text(comment(w, "")).close();
        }
        String title = plain(name.replaceAll("(?i)(\\.pp|\\.json|\\.txt|\\s*\\(\\d+\\))+$", ""));
        return j.closeList().key("steps").text(file.plan("")).key("program").text(file.program(title.isEmpty() ? "Pedro paths" : title))
                .close().toString();
    }

    // ---- Reading the file ------------------------------------------------------------------------

    private static Map<?, ?> map(Object o) {
        return o instanceof Map ? (Map<?, ?>) o : Collections.emptyMap();
    }

    private static List<?> list(Object o) {
        return o instanceof List ? (List<?>) o : Collections.emptyList();
    }

    private static double number(Map<?, ?> m, String key) {
        Object o = m.get(key);
        if (o instanceof String) {
            try {
                return Double.parseDouble((String) o);
            } catch (NumberFormatException e) {
                return 0;
            }
        }
        return o instanceof Double ? (Double) o : 0;
    }

    private static String text(Object o) {
        return o instanceof String ? (String) o : "";
    }

    private static Vec2 place(Map<?, ?> m) {
        return new Vec2(MIDDLE - number(m, "y"), number(m, "x") - MIDDLE);
    }

    private static double heading(Map<?, ?> m, String key) {
        return wrap(number(m, key) + 90);
    }

    /** The same angle from -180, which is left out, to 180 degrees. */
    private static double wrap(double degrees) {
        double d = degrees % 360;
        return d > 180 ? d - 360 : d <= -180 ? d + 360 : d;
    }

    private void convert(Map<?, ?> file) {
        Map<?, ?> start = map(file.get("startPoint"));
        if (start.isEmpty() || !(file.get("lines") instanceof List)) {
            throw new IllegalArgumentException("This is not a file of Pedro Pathing's visualizer.");
        }
        cursor = place(start);
        collect(list(file.get("lines")), null, null);
        if (routes.isEmpty()) throw new IllegalArgumentException("There is no line in this file.");
        wait(list(file.get("sequence")));

        cursor = routes.get(0).lines.get(0).points[0];
        facing = heading(start, "headingDeg");
        Line first = null;
        for (Route r : routes) for (Line each : r.lines) if (first == null && each.length >= NOWHERE) first = each;
        if (!(start.get("headingDeg") instanceof Double)) { // an older file
            Rule its = rule(text(start.get("heading")), start);
            if (!its.type.equals("tangential")) facing = its.start;
            else if (first != null) facing = wrap(direction(first.points, 0) + (its.reversed ? 180 : 0));
        }
        if (first != null && first == routes.get(0).lines.get(0) && first.group == null && first.rules.get(0).type.equals("linear")) {
            facing = first.rules.get(0).start; // Pedro's code counts on this one
        }
        facesFirst = facing;
        for (Route r : routes) follow(r);
    }

    private void collect(List<?> all, Route into, Group group) {
        for (Object each : all) {
            Map<?, ?> its = map(each);
            Route route = into == null ? new Route(text(its.get("name"))) : into;
            int before = route.lines.size();
            if (its.get("segments") instanceof List) {
                Group inner = group;
                if (group == null && its.get("heading") instanceof Map) {
                    inner = new Group();
                    inner.rules = rules(its);
                }
                collect(list(its.get("segments")), route, inner);
            } else if (its.get("endPoint") instanceof Map) {
                Line line = new Line(points(its), group == null ? rules(its) : group.rules, group);
                cursor = line.points[line.points.length - 1];
                route.lines.add(line);
            }
            if (route.lines.size() == before) continue;
            Line last = route.lines.get(route.lines.size() - 1);
            lines.put(text(its.get("id")), last);
            addWait(route.lines.get(before).before, its, "waitBefore");
            addWait(last.after, its, "waitAfter");
            if (into == null) routes.add(route);
        }
    }

    private static void addWait(List<Wait> to, Map<?, ?> line, String key) {
        Map<?, ?> older = map(line.get(key));
        double ms = line.containsKey(key + "Ms") ? number(line, key + "Ms") : number(older, "durationMs");
        String name = line.containsKey(key + "Name") ? text(line.get(key + "Name")) : text(older.get("name"));
        if (ms > 0) to.add(new Wait(ms / 1000, name));
    }

    /** Puts the waiting times between the lines. */
    private void wait(List<?> sequence) {
        Line last = null;
        for (Object each : sequence) {
            Map<?, ?> its = map(each);
            if (its.get("kind") instanceof String && its.get("kind").equals("wait")) {
                double ms = number(its, "durationMs");
                if (ms > 0) (last == null ? routes.get(0).lines.get(0).before : last.after).add(new Wait(ms / 1000, text(its.get("name"))));
            } else if (lines.containsKey(text(its.get("lineId")))) {
                last = lines.get(text(its.get("lineId")));
            }
        }
    }

    private Vec2[] points(Map<?, ?> line) {
        List<Vec2> all = new ArrayList<>();
        all.add(cursor);
        List<?> through = list(line.get("throughPoints"));
        for (Object each : through.isEmpty() ? list(line.get("controlPoints")) : through) all.add(place(map(each)));
        all.add(place(map(line.get("endPoint"))));
        Vec2[] points = all.toArray(new Vec2[0]);
        return through.isEmpty() ? points : bendsThrough(points);
    }

    private static List<Rule> rules(Map<?, ?> its) {
        Object heading = its.get("heading");
        Map<?, ?> from = heading instanceof Map ? (Map<?, ?>) heading : map(its.get("endPoint"));
        String type = text(heading instanceof Map ? from.get("type") : heading instanceof String ? heading : from.get("heading"));
        if (!type.equals("piecewise")) return Collections.singletonList(rule(type, from));

        List<Rule> all = new ArrayList<>();
        for (Object each : list(map(from.get("piecewiseHeading")).get("segments"))) {
            Map<?, ?> segment = map(each);
            Rule r = rule(text(segment.get("interpolationType")), map(segment.get("parameters")));
            r.from = number(segment, "startProgress");
            r.to = number(segment, "endProgress");
            r.reversed = Boolean.TRUE.equals(segment.get("reversed"));
            r.goesOn = Boolean.TRUE.equals(segment.get("continueFromPrevious"));
            all.add(r);
        }
        if (all.isEmpty()) all.add(rule("", from));
        Collections.sort(all, (a, b) -> Double.compare(a.from, b.from));
        for (int i = 0; i < all.size(); i++) { // without gaps
            all.get(i).from = i == 0 ? 0 : all.get(i - 1).to;
            all.get(i).to = i == all.size() - 1 ? 1 : Math.max(all.get(i).from, Math.min(1, all.get(i).to));
        }
        all.get(0).goesOn = false;
        return all;
    }

    private static Rule rule(String type, Map<?, ?> from) {
        Rule r = new Rule();
        if (type.equals("constant") || type.equals("linear") || type.equals("facing-point")) r.type = type;
        r.start = heading(from, type.equals("constant") ? "degrees" : "startDeg");
        r.end = type.equals("constant") ? r.start : heading(from, "endDeg");
        r.reversed = Boolean.TRUE.equals(from.get("reverse"));
        if (from.get("point") instanceof Map) r.point = place(map(from.get("point")));
        return r;
    }

    // ---- Curves ----------------------------------------------------------------------------------

    private static Vec2 at(Vec2[] points, double t) {
        return corner(points, 0, t, t);
    }

    /** The point number k that the part of a curve between two parameters bends toward. */
    private static Vec2 corner(Vec2[] points, int k, double from, double to) {
        Vec2[] p = points.clone();
        for (int n = p.length - 1, round = 0; n > 0; n--, round++) {
            double t = round < k ? to : from;
            for (int i = 0; i < n; i++) p[i] = p[i].plus(p[i + 1].minus(p[i]).times(t));
        }
        return p[0];
    }

    /** The heading of the curve at its start or end. */
    private static double direction(Vec2[] points, int end) {
        int n = points.length - 1;
        for (int i = 1; i <= n; i++) {
            Vec2 way = end == 0 ? points[i].minus(points[0]) : points[n].minus(points[n - i]);
            if (way.norm() > 1e-6) return Math.toDegrees(Math.atan2(way.y, way.x));
        }
        return 0;
    }

    /** What the curve bends toward that passes these points at evenly spaced parameters. */
    private static Vec2[] bendsThrough(Vec2[] through) {
        int n = through.length - 1;
        double[][] a = new double[n + 1][n + 3];
        for (int i = 0; i <= n; i++) {
            double t = (double) i / n, choose = 1;
            for (int k = 0; k <= n; k++) {
                a[i][k] = choose * Math.pow(t, k) * Math.pow(1 - t, n - k);
                choose = choose * (n - k) / (k + 1);
            }
            a[i][n + 1] = through[i].x;
            a[i][n + 2] = through[i].y;
        }
        for (int c = 0; c <= n; c++) {
            int best = c;
            for (int i = c; i <= n; i++) if (Math.abs(a[i][c]) > Math.abs(a[best][c])) best = i;
            double[] row = a[best];
            a[best] = a[c];
            a[c] = row;
            for (int i = 0; i <= n; i++) {
                double f = i == c ? 0 : a[i][c] / row[c];
                for (int k = c; k < n + 3; k++) a[i][k] -= f * row[k];
            }
        }
        Vec2[] bends = new Vec2[n + 1];
        for (int i = 0; i <= n; i++) bends[i] = new Vec2(a[i][n + 1] / a[i][i], a[i][n + 2] / a[i][i]);
        bends[0] = through[0];
        bends[n] = through[n];
        return bends;
    }

    // ---- Writing the code ------------------------------------------------------------------------

    /** Writes the paths for some lines. There is more than one if the robot waits or turns on the spot between them. */
    private void follow(Route route) {
        List<Line> together = new ArrayList<>();
        for (Line line : route.lines) {
            boolean turns = line.length < NOWHERE;
            if (turns || !line.before.isEmpty()) write(route.name, together);
            for (Wait w : line.before) step("waitSeconds(" + number(w.seconds) + ")", w.name);
            if (turns) turn(line.rules.get(line.rules.size() - 1));
            else together.add(line);
            if (!line.after.isEmpty()) write(route.name, together);
            for (Wait w : line.after) step("waitSeconds(" + number(w.seconds) + ")", w.name);
        }
        write(route.name, together);
    }

    private void step(String what, String remark) {
        steps.add(what);
        remarks.add(remark);
    }

    private void turn(Rule r) {
        if (!(r.type.equals("constant") || r.type.equals("linear")) || r.goesOn || off(r.end, facing) < NOWHERE) return;
        facing = r.end;
        previous = null;
        step("robot.drive.turnTo(" + number(facing) + ")", "");
    }

    private static double off(double a, double b) {
        return Math.abs(wrap(a - b));
    }

    private void write(String name, List<Line> together) {
        if (together.isEmpty()) return;
        Written w = new Written();
        w.name = free(camel(name));
        StringBuilder code = new StringBuilder();
        if (previous == null) {
            code.append("Path.from(").append(numbers(cursor)).append(", ").append(number(facing)).append(')');
        } else {
            code.append("Path.after(").append(previous).append(')');
        }
        String later = KEEP; // how the robot faces on each new piece, until something else is said
        for (Line line : together) {
            double all = line.group == null ? line.length : line.group.length;
            double first = line.inGroup / all, last = (line.inGroup + line.length) / all;
            for (Rule r : line.rules) {
                double from = Math.max(first, r.from), to = Math.min(last, r.to);
                if ((to - from) * all < NOWHERE) continue;
                Vec2[] p = part(line, (from - first) * all / line.length, (to - first) * all / line.length);
                drive(code, p);
                String says = face(r, from, to, p, w.comments);
                if (says.equals(later)) continue;
                code.append(says);
                if (!says.startsWith(".turnTo")) later = says;
            }
        }
        w.code = code.append(BREAK).append(".build()").toString();
        written.add(w);
        step("robot.drive.follow(" + w.name + ")", "");
        previous = w.name;
        together.clear();
    }

    private static Vec2[] part(Line line, double from, double to) {
        if (from < 1e-6 && to > 1 - 1e-6) return line.points;
        double a = line.parameterAt(from), b = line.parameterAt(to);
        Vec2[] p = new Vec2[line.points.length];
        for (int k = 0; k < p.length; k++) p[k] = corner(line.points, k, a, b);
        return p;
    }

    private void drive(StringBuilder code, Vec2[] p) {
        Vec2 end = p[p.length - 1];
        if (p.length == 2) {
            code.append(BREAK).append(".lineTo(").append(numbers(end)).append(')');
        } else if (p.length == 3) {
            code.append(BREAK).append(".curveTo(").append(numbers(p[1])).append(", ").append(numbers(end)).append(')');
        } else {
            code.append(BREAK).append(".curveTo(Vec2.of(").append(numbers(end)).append(')');
            for (int i = 1; i < p.length - 1; i++) code.append(", Vec2.of(").append(numbers(p[i])).append(')');
            code.append(')');
        }
        cursor = end;
    }

    /** What the code says about the heading on a piece, and keeps in mind how the robot faces at its end. */
    private String face(Rule r, double from, double to, Vec2[] p, List<String> comments) {
        double before = facing;
        Vec2 end = p[p.length - 1];
        switch (r.type) {
            case "constant":
                if (r.goesOn) return KEEP;
                facing = r.end;
                if (from <= r.from && off(before, facing) > JUMP) comments.add(atOnce(facing));
                break;
            case "linear":
                double rate = wrap(r.end - r.start) / (r.to - r.from), now = wrap(r.start + rate * (from - r.from));
                facing = to >= r.to ? r.end : wrap(r.start + rate * (to - r.from));
                if (!r.goesOn && off(before, now) > JUMP) comments.add(atOnce(now));
                if (r.reversed) comments.add("In Pedro, the robot turns the long way round. Here it turns the short way.");
                break;
            case "facing-point":
                facing = wrap(Math.toDegrees(Math.atan2(r.point.y - end.y, r.point.x - end.x)) + (r.reversed ? 180 : 0));
                if (!r.reversed) return ".facePoint(" + numbers(r.point) + ")";
                comments.add("In Pedro, the back of the robot faces a point all the way. Here it only does at the end.");
                break;
            default:
                facing = wrap(direction(p, 1) + (r.reversed ? 180 : 0));
                return r.reversed ? ".faceBackward()" : ".faceForward()";
        }
        return off(facing, before) < NOWHERE ? KEEP : ".turnTo(" + number(facing) + ")";
    }

    private static String atOnce(double heading) {
        return "In Pedro, the robot turns to " + number(heading) + " degrees at once. Here it turns on the way.";
    }

    private static String numbers(Vec2 p) {
        return number(p.x) + ", " + number(p.y);
    }

    /** A number as people write it, with two decimals at most. */
    private static String number(double v) {
        long all = Math.round(Math.abs(v) * 100), rest = all % 100;
        String s = (v < 0 && all > 0 ? "-" : "") + all / 100;
        return rest == 0 ? s : s + "." + rest / 10 + (rest % 10 == 0 ? "" : rest % 10);
    }

    /** The steps of the autonomous, one on each line. */
    private String plan(String before) {
        StringBuilder s = new StringBuilder("sequence(");
        for (int i = 0; i < steps.size(); i++) {
            s.append('\n').append(before).append("        ").append(steps.get(i)).append(i + 1 < steps.size() ? "," : ");");
            if (!remarks.get(i).isEmpty()) s.append(" // ").append(remarks.get(i));
        }
        return s.toString();
    }

    private static String comment(Written w, String before) {
        StringBuilder s = new StringBuilder();
        for (String each : new LinkedHashSet<>(w.comments)) s.append(before).append("// ").append(each).append('\n');
        return s.toString();
    }

    private String program(String title) {
        StringBuilder s = new StringBuilder("package org.firstinspires.ftc.teamcode.autos;\n\n");
        boolean bends = false;
        for (Written w : written) bends |= w.code.contains("Vec2.of");
        s.append("import com.qualcomm.robotcore.eventloop.opmode.Autonomous;\n")
                .append("import io.github.rejatkrishnan.lodestar.command.Command;\n")
                .append("import io.github.rejatkrishnan.lodestar.ftc.LodestarAuto;\n")
                .append("import io.github.rejatkrishnan.lodestar.geometry.Pose;\n")
                .append(bends ? "import io.github.rejatkrishnan.lodestar.geometry.Vec2;\n" : "")
                .append("import io.github.rejatkrishnan.lodestar.path.Path;\n")
                .append("import org.firstinspires.ftc.teamcode.Robot;\n\n");
        String name = camel(title);
        name = name.isEmpty() ? "PedroPaths" : Character.toUpperCase(name.charAt(0)) + name.substring(1);
        s.append("/** The paths of \"").append(title).append("\", which were drawn with Pedro Pathing's visualizer. */\n")
                .append("@Autonomous(name = \"").append(title).append("\")\n")
                .append("public class ").append(CLASSES.contains(name) ? name + "Auto" : name).append(" extends LodestarAuto {\n")
                .append("    private final Robot robot = use(new Robot());\n\n");
        for (Written w : written) {
            s.append(comment(w, "    ")).append("    private final Path ").append(w.name).append(" = ")
                    .append(w.code.replace("\n", "\n    ")).append(";\n\n");
        }
        Line first = routes.get(0).lines.get(0);
        boolean drives = first.length >= NOWHERE && !written.isEmpty();
        s.append("    @Override\n    protected Pose startPose() {\n        return ")
                .append(drives ? written.get(0).name + ".start()" : "Pose.of(" + numbers(first.points[0]) + ", " + number(facesFirst) + ")")
                .append(";\n    }\n\n")
                .append("    @Override\n    protected Command plan() {\n        return ").append(plan("        ")).append("\n    }\n}\n");
        return s.toString();
    }

    // ---- Names -----------------------------------------------------------------------------------

    /** Only what may stand in a comment and in the name of a program. */
    private static String plain(String name) {
        return name.replaceAll("[^\\p{L}\\p{N} .,_()+&-]", " ").trim().replaceAll("\\s+", " ");
    }

    /** "Drive out" becomes driveOut. */
    private static String camel(String name) {
        StringBuilder s = new StringBuilder();
        for (String word : name.split("[^A-Za-z0-9]+")) {
            if (word.isEmpty()) continue;
            if (word.length() > 1 && word.equals(word.toUpperCase(Locale.US))) word = word.toLowerCase(Locale.US);
            char c = word.charAt(0);
            s.append(s.length() == 0 ? Character.toLowerCase(c) : Character.toUpperCase(c)).append(word, 1, word.length());
        }
        return s.length() > 0 && Character.isDigit(s.charAt(0)) ? "path" + s : s.toString();
    }

    /** This name, or a similar one if something else is called like this. */
    private String free(String name) {
        String wanted = name.isEmpty() ? "path" + (written.size() + 1) : name;
        if (OTHER_MEANING.contains(wanted.toLowerCase(Locale.US))) wanted += "Path";
        String its = wanted;
        for (int i = 2; !taken.add(its.toLowerCase(Locale.US)); i++) its = wanted + (Character.isDigit(wanted.charAt(wanted.length() - 1)) ? "_" : "") + i;
        return its;
    }
}
