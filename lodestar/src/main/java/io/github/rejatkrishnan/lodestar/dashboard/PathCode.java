package io.github.rejatkrishnan.lodestar.dashboard;

import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Commands;
import io.github.rejatkrishnan.lodestar.dashboard.JavaCode.Named;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.path.PathBuilder;
import io.github.rejatkrishnan.lodestar.path.PathEvent;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

/**
 * Finds the paths in a piece of Java code and works them out, without compiling or running it.
 *
 * <p>It understands the calls that make paths, poses and points, arithmetic, and names that get their value somewhere in the code. It
 * remembers where each number is written, so that the path maker can change it right there. Everything is read as for the red alliance.
 */
final class PathCode {
    /** What the code itself does not tell. */
    interface Project {
        /** The code with the class of this name, or null. */
        String codeOf(String className);

        /** The size of the robot in inches. */
        double length();

        double width();
    }

    /** A number, and where it is written. */
    static final class Num {
        final double value;
        /** True if Java calculates with it in whole numbers. */
        final boolean whole;
        /** Where it is written in the code. -1 if it is calculated or stands in another file. */
        final int from, to;
        /** The class with the file it stands in, or null. */
        final String file;
        /** For an angle in radians: the same in degrees, as it is written. */
        final Num degrees;
        /** True if it is kept in an int, so that no other number may be written there. */
        final boolean onlyWhole;

        Num(double value, boolean whole, int from, int to, String file, Num degrees) {
            this(value, whole, from, to, file, degrees, false);
        }

        private Num(double value, boolean whole, int from, int to, String file, Num degrees, boolean onlyWhole) {
            this.value = value;
            this.whole = whole;
            this.from = from;
            this.to = to;
            this.file = file;
            this.degrees = degrees;
            this.onlyWhole = onlyWhole;
        }

        static Num calculated(double value) {
            return new Num(value, false, -1, -1, null, null);
        }

        static Num radians(Num degrees) {
            return new Num(Math.toRadians(degrees.value), false, -1, -1, null, degrees);
        }

        Num as(boolean nowWhole) {
            return new Num(nowWhole ? (long) value : value, nowWhole, from, to, file, degrees, onlyWhole);
        }

        Num inAnInt() {
            return new Num((long) value, true, from, to, file, degrees, true);
        }

        Num in(String otherFile) {
            return file != null ? this : new Num(value, whole, -1, -1, from < 0 ? null : otherFile, null);
        }

        Num inDegrees() {
            return degrees != null ? degrees : calculated(Math.toDegrees(value));
        }
    }

    /** A pose, or a point if it has no heading. The heading is in degrees. */
    static final class Spot {
        final Num x, y, heading;
        /** How the code calls it, or null. */
        final String name;

        Spot(Num x, Num y, Num heading, String name) {
            this.x = x;
            this.y = y;
            this.heading = heading;
            this.name = name;
        }

        static Spot calculated(Pose p) {
            return new Spot(Num.calculated(p.x), Num.calculated(p.y), Num.calculated(p.headingDegrees()), null);
        }

        static Spot calculated(Vec2 p) {
            return new Spot(Num.calculated(p.x), Num.calculated(p.y), null, null);
        }

        Spot in(String file) {
            return new Spot(x.in(file), y.in(file), heading == null ? null : heading.in(file), null);
        }

        Pose pose() {
            return Pose.of(x.value, y.value, heading == null ? 0 : heading.value);
        }

        Vec2 point() {
            return new Vec2(x.value, y.value);
        }
    }

    /** One call, such as {@code .lineTo(44, -12.75)}: its dot, its name, and what stands between its parentheses. */
    static final class Call {
        String name;
        int dot, nameFrom, nameTo, inFrom, inTo;
        /** Where each argument begins and ends. */
        final List<int[]> arguments = new ArrayList<>();

        /** Just behind the closing parenthesis. */
        int end() {
            return inTo + 1;
        }
    }

    /** One {@code lineTo}, {@code curveTo} or {@code through}, with the calls behind it that belong to it. */
    static final class Piece {
        Call call;
        Spot end;
        final List<Spot> bends = new ArrayList<>();
        /** The call that says how the robot faces on it, such as "turnTo", also when it stands further up. */
        String facing = "keepHeading";
        /** That call, if it belongs to this piece, and its number or point. */
        Call face;
        Num degrees;
        Spot aim;
        /** The call that limits the speed, if it belongs to this piece, and its number. */
        Call speed;
        Num limit;
        /** What happens on the way. */
        final List<Action> actions = new ArrayList<>();
        /** Where the calls that belong to this piece end. */
        int to;
        /** Inches from the start of the path to the end of this piece, or to where the corner behind it begins. */
        double distance;
    }

    /** A {@code doAt}: how far along its piece it is, in inches from the start of the path as well, and what it does. */
    static final class Action {
        Num fraction;
        double distance;
        String text;
    }

    /** One path in the code. */
    static final class Found {
        /** The variable it is kept in, or null. */
        String name;
        /** What to call it on the page. */
        String label;
        int line;
        /** From "Path" to the end of the last call. */
        int from, to;
        Spot start;
        /** The path it is after, or null. An empty name if that path has none. */
        String after;
        final List<Piece> pieces = new ArrayList<>();
        /** Where another piece can be added. */
        int addAt;
        /** The path, or null if the code could not be followed. Then {@link #problem} says why. */
        Path path;
        String problem;
        int problemLine;
        /** Something to know about a path that works. */
        String warning;
        /** If the path is made in a method that gets something: the line with the call that was taken. */
        int calledAt;
        /** The statement it is in: its beginning, its end, and the name in it. All -1 if it is not a statement of its own. */
        int statementFrom = -1, statementTo = -1, nameFrom = -1;

        /** Where the robot stands at the end, with the places where the numbers are written. */
        Spot end() {
            Pose p = path.end();
            Piece last = pieces.get(pieces.size() - 1);
            Num heading = last.face != null && last.degrees != null ? last.degrees
                    : last.face == null && last.end.heading != null ? last.end.heading : Num.calculated(p.headingDegrees());
            return new Spot(last.end.x, last.end.y, heading, last.face == null ? last.end.name : null);
        }
    }

    /** Says what the code does not tell. */
    private static final class Puzzled extends RuntimeException {
        final int token;

        Puzzled(String message, int token) {
            super(message);
            this.token = token;
        }
    }

    /** So deep may methods call each other. */
    private static final int DEEPEST = 25;

    private final String text;
    private final JavaCode code;
    private final Project project;
    private final Map<String, PathCode> files;

    private final Map<Named, Object> known = new HashMap<>();
    private final Set<Named> busy = new HashSet<>();
    private final Map<Integer, Found> chains = new HashMap<>();
    /** What the parameters of the methods that are being worked out stand for. */
    private final List<Map<Named, Object>> given = new ArrayList<>();
    /** How often such a parameter was used, and the last line that a parameter was taken from. */
    private int uses, calledAt;
    private final Map<Named, Integer> calls = new HashMap<>();

    PathCode(String text, Project project) {
        this(text, project, new HashMap<>());
        for (JavaCode.Type t : code.types()) files.put(t.name, this);
    }

    private PathCode(String text, Project project, Map<String, PathCode> files) {
        this.text = text;
        this.project = project;
        this.files = files;
        code = new JavaCode(text);
    }

    /** Every path in the code, from top to bottom. */
    List<Found> paths() {
        List<Found> all = new ArrayList<>();
        for (int i = 0; i + 3 < code.size(); i++) if (beginsPath(i)) all.add(chain(i));
        return all;
    }

    private boolean beginsPath(int i) {
        return is(i, "Path") && is(i + 1, ".") && (is(i + 2, "from") || is(i + 2, "after")) && is(i + 3, "(") && !is(i - 1, ".");
    }

    private boolean is(int token, String what) {
        return code.is(token, what);
    }

    // ---- What names stand for ------------------------------------------------------------------------------

    private static boolean isValue(String type) {
        switch (type) {
            case "double": case "float": case "int": case "long": case "boolean":
            case "Double": case "Integer": case "Boolean": case "Pose": case "Vec2": case "Path": return true;
            default: return false;
        }
    }

    /** What a name is declared as, here or in a class that this one extends. Null for the name of a class. */
    private String typeOf(String name, int at, boolean onlyFields) {
        Named n = code.declaration(name, at, onlyFields);
        if (n != null) return n.type;
        for (JavaCode.Type t : code.typesAround(at)) {
            for (String parent : t.parents) {
                PathCode its = fileOf(parent);
                int inside = its == null ? -1 : its.insideOf(parent);
                String type = inside < 0 || its == this && inside == at ? null : its.typeOf(name, inside, true);
                if (type != null) return type;
            }
        }
        return null;
    }

    /** The value of a name, or of a method with these arguments, as seen from a word. Null if there is no such thing. */
    private Object look(String name, List<Object> arguments, int at, boolean onlyFields, int asked) {
        if (arguments == null) {
            Named n = code.declaration(name, at, onlyFields);
            if (n != null) return valueOf(n, at, asked);
        } else {
            Named m = code.method(name, arguments.size(), at);
            if (m != null) return call(m, arguments, asked);
        }
        for (JavaCode.Type t : code.typesAround(at)) {
            for (String parent : t.parents) {
                Object value = member(parent, name, arguments, asked);
                if (value != null) return value;
            }
        }
        return null;
    }

    /** The same for what belongs to a class, which may be in another file. */
    private Object member(String className, String name, List<Object> arguments, int asked) {
        PathCode its = fileOf(className);
        int inside = its == null ? -1 : its.insideOf(className);
        if (inside < 0) return null;
        if (its == this) return look(name, arguments, inside, true, asked);
        try {
            Object value = its.look(name, arguments, inside, true, 0);
            if (value instanceof Num) return ((Num) value).in(className);
            if (value instanceof Spot) return ((Spot) value).in(className);
            return value instanceof Found ? ((Found) value).path : value;
        } catch (Puzzled p) {
            throw new Puzzled(p.getMessage() + " (in " + className + ".java)", asked);
        }
    }

    private PathCode fileOf(String className) {
        if (!files.containsKey(className)) {
            String its = project.codeOf(className);
            files.put(className, its == null ? null : new PathCode(its, project, files));
        }
        return files.get(className);
    }

    /** A word inside of a class, or -1 if this file does not have it. */
    private int insideOf(String className) {
        for (JavaCode.Type t : code.types()) if (t.name.equals(className)) return t.open + 1;
        return -1;
    }

    private Object valueOf(Named declared, int at, int asked) {
        if (declared.method != null) return parameter(declared, asked);
        Named n = code.valueAt(declared, at);
        if (known.containsKey(n)) return known.get(n);
        if (n.value < 0) throw new Puzzled("This page cannot tell what " + n.name + " is", asked);
        if (code.changes(declared)) throw new Puzzled(n.name + " changes in the code, so this page cannot tell what it is", asked);
        if (!busy.add(n)) throw new Puzzled(n.name + " depends on itself", asked);
        int before = uses;
        Object value;
        try {
            value = as(declared.type, new Reader(n.value).expression());
        } finally {
            busy.remove(n);
        }
        if (uses == before) known.put(n, value);
        return value;
    }

    /** Java makes a double out of a whole number when that is what the variable is. */
    private static Object as(String type, Object value) {
        if (!(value instanceof Num)) return value;
        Num x = (Num) value;
        if (type.equals("int") || type.equals("long")) return x.inAnInt();
        return x.whole && (type.equals("double") || type.equals("float")) ? x.as(false) : x;
    }

    /** What a parameter of a method stands for. */
    private Object parameter(Named p, int asked) {
        for (int k = given.size() - 1; k >= 0; k--) {
            if (!given.get(k).containsKey(p)) continue;
            uses++;
            Object value = given.get(k).get(p);
            if (value instanceof Puzzled) throw new Puzzled(((Puzzled) value).getMessage(), asked);
            return as(p.type, value);
        }
        if (!known.containsKey(p)) {
            // A path in a method that gets something: go by the first call that can be followed.
            if (!busy.add(p)) throw new Puzzled(p.name + " depends on itself", asked);
            try {
                for (int open : code.callsOf(p.method)) {
                    List<int[]> all = code.arguments(open);
                    if (all.size() != p.method.parameters.size()) continue;
                    try {
                        known.put(p, as(p.type, argument(all.get(p.index))));
                        calls.put(p, code.lineOf(open));
                        break;
                    } catch (Puzzled e) {
                        // Another call may be clearer.
                    }
                }
            } finally {
                busy.remove(p);
            }
        }
        if (!known.containsKey(p)) throw new Puzzled("This page cannot tell what " + p.name + " is here", asked);
        calledAt = calls.get(p);
        return known.get(p);
    }

    private Object argument(int[] place) {
        Reader r = new Reader(place[0]);
        Object value = r.expression();
        if (r.i != place[1]) throw r.puzzled();
        return value;
    }

    /** What a method returns. */
    private Object call(Named m, List<Object> arguments, int asked) {
        if (m.value < 0) throw new Puzzled("This page cannot tell what " + m.name + "(...) returns", asked);
        if (given.size() >= DEEPEST) throw new Puzzled(m.name + "(...) calls itself", asked);
        Map<Named, Object> its = new HashMap<>();
        for (int k = 0; k < arguments.size(); k++) its.put(m.parameters.get(k), arguments.get(k));
        given.add(its);
        try {
            return as(m.type, new Reader(m.value).expression());
        } finally {
            given.remove(given.size() - 1);
        }
    }

    // ---- Paths ---------------------------------------------------------------------------------------------

    /** The path that begins at a word. */
    private Found chain(int token) {
        Found f = chains.get(token);
        if (f != null && given.isEmpty()) return f;
        f = new Found();
        // Inside of a method that was called with something, the path is only good for this call.
        if (given.isEmpty()) chains.put(token, f);
        f.from = code.begin(token);
        f.to = f.addAt = code.end(token);
        f.line = code.lineOf(token);
        nameIt(f, token);
        int before = calledAt;
        calledAt = 0;
        try {
            new Reader(token).path(f);
        } catch (Puzzled p) {
            f.path = null;
            f.problem = p.getMessage();
            f.problemLine = code.lineOf(p.token);
        } catch (IllegalStateException | IllegalArgumentException e) {
            f.path = null;
            f.problem = e.getMessage();
            f.problemLine = f.line;
        }
        f.calledAt = calledAt;
        calledAt = before;
        return f;
    }

    /** Finds the variable a path is kept in, and the statement around it. */
    private void nameIt(Found f, int token) {
        int first = token;
        while (first > 0 && !is(first - 1, ";") && !is(first - 1, "{") && !is(first - 1, "}")) first--;
        Named method = code.methodAround(token);
        boolean returned = false;
        for (int k = first; k < token; k++) returned |= is(k, "return");
        f.label = returned && method != null ? method.name + (method.parameters.isEmpty() ? "()" : "(...)") : "line " + f.line;
        // In "Path toRow = near ? shortWay() : Path.from(...)", the first path that is written out goes by that name.
        boolean one = true;
        for (int k = token - 1; k > first; k--) {
            one &= !beginsPath(k);
            if (one && is(k + 1, "=") && is(k - 1, "Path")) f.label = code.word(k);
        }
        int i = token - 1;
        while (i >= 0 && (code.isWord(i) || is(i, ".") || is(i, "(")) && !is(i, "return")) i--;
        if (!is(i, "=") || !code.isWord(i - 1)) return;
        boolean isPath = is(i - 2, "Path");
        boolean turned = i + 5 == token && is(i + 2, ".") && is(i + 3, "path") && is(i + 4, "(");
        if (!isPath && i + 1 != token && !turned) return; // it is an argument of something else
        f.name = f.label = code.word(i - 1);
        f.statementFrom = code.begin(first);
        f.nameFrom = code.begin(i - 1);
    }

    private boolean isTurned(int token) {
        return is(token - 1, "(") && is(token - 2, "path") && is(token - 3, ".");
    }

    /** The word that is written at a place in the code. */
    private int tokenAt(int place) {
        int low = 0, high = code.size() - 1;
        while (low < high) {
            int middle = (low + high + 1) >>> 1;
            if (code.begin(middle) <= place) low = middle;
            else high = middle - 1;
        }
        return low;
    }

    // ---- Working things out --------------------------------------------------------------------------------

    /** Works out expressions. The values are of type Num, Spot, Boolean, Alliance, Found or Path. */
    private final class Reader {
        private int i;

        Reader(int first) {
            i = first;
        }

        private Puzzled puzzled() {
            return new Puzzled("This page cannot follow \"" + code.word(i) + "\" here", i);
        }

        private void expect(String what) {
            if (!is(i, what)) throw puzzled();
            i++;
        }

        // ---- Arithmetic ------------------------------------------------------------------------------------

        Object expression() {
            int token = i;
            Object a = either();
            if (!is(i, "?")) return a;
            boolean yes = truth(a, token);
            i++;
            Object value = yes ? expression() : null;
            if (!yes) skip();
            expect(":");
            if (!yes) return expression();
            skip();
            return value;
        }

        /** Goes to the end of an expression that is not needed. */
        private void skip() {
            int inside = 0;
            while (i < code.size() && !is(i, ",") && !is(i, ";") && !is(i, ")") && !is(i, "}") && !is(i, "]")) {
                if (is(i, "?")) inside++;
                if (is(i, ":") && inside-- == 0) return;
                i = code.next(i);
            }
        }

        private Object either() {
            Object a = both();
            while (is(i, "||")) {
                int sign = i++;
                Object b = both();
                a = truth(a, sign) | truth(b, sign);
            }
            return a;
        }

        private Object both() {
            Object a = comparison();
            while (is(i, "&&")) {
                int sign = i++;
                Object b = comparison();
                a = truth(a, sign) & truth(b, sign);
            }
            return a;
        }

        private Object comparison() {
            Object a = sum();
            while (is(i, "==") || is(i, "!=") || is(i, "<") || is(i, ">") || is(i, "<=") || is(i, ">=")) {
                String sign = code.word(i);
                int token = i++;
                Object b = sum();
                if (a instanceof Num && b instanceof Num) {
                    double x = ((Num) a).value, y = ((Num) b).value;
                    switch (sign) {
                        case "<": a = x < y; break;
                        case ">": a = x > y; break;
                        case "<=": a = x <= y; break;
                        case ">=": a = x >= y; break;
                        default: a = x == y ^ sign.equals("!="); break;
                    }
                } else if (sign.length() == 2 && sign.charAt(0) != '<' && sign.charAt(0) != '>' && a.getClass() == b.getClass()) {
                    a = a.equals(b) ^ sign.equals("!=");
                } else {
                    throw new Puzzled("This page cannot follow \"" + sign + "\" here", token);
                }
            }
            return a;
        }

        private boolean truth(Object value, int token) {
            if (value instanceof Boolean) return (Boolean) value;
            throw new Puzzled("This page expects true or false here", token);
        }

        private Object sum() {
            Object a = product();
            while (is(i, "+") || is(i, "-")) {
                int sign = i++;
                Num x = number(a, sign), y = number(product(), sign);
                a = new Num(is(sign, "+") ? x.value + y.value : x.value - y.value, x.whole && y.whole, -1, -1, null, null);
            }
            return a;
        }

        private Object product() {
            Object a = signed();
            while (is(i, "*") || is(i, "/") || is(i, "%")) {
                int sign = i++;
                Num x = number(a, sign), y = number(signed(), sign);
                double value = is(sign, "*") ? x.value * y.value : is(sign, "/") ? x.value / y.value : x.value % y.value;
                a = new Num(value, false, -1, -1, null, null).as(x.whole && y.whole); // Java drops what is behind the point
            }
            return a;
        }

        private Object signed() {
            if (is(i, "!")) {
                int sign = i++;
                return !truth(signed(), sign);
            }
            if (!is(i, "-") && !is(i, "+")) return simple();
            int sign = i++;
            Num x = number(signed(), sign);
            // "-12.75" is one number, sign and all.
            boolean written = i == sign + 2 && x.from == code.begin(sign + 1);
            return new Num(is(sign, "-") ? -x.value : x.value, x.whole, written ? code.begin(sign) : -1, written ? x.to : -1, null, null);
        }

        private Num number(Object value, int token) {
            if (value instanceof Num) return (Num) value;
            throw new Puzzled("This page expects a number here", token);
        }

        private Num number() {
            int token = i;
            return number(expression(), token);
        }

        private Num second() {
            expect(",");
            return number();
        }

        // ---- Names and calls -------------------------------------------------------------------------------

        private Object simple() {
            if (is(i, "(")) {
                i++;
                if (is(i + 1, ")") && (is(i, "int") || is(i, "long") || is(i, "double") || is(i, "float"))) { // a cast
                    boolean whole = is(i, "int") || is(i, "long");
                    i += 2;
                    int token = i;
                    return Num.calculated(number(signed(), token).value).as(whole);
                }
                Object inside = expression();
                expect(")");
                return parts(inside);
            }
            char c = code.word(i).charAt(0);
            if (JavaCode.isDigit(c) || c == '.' && code.word(i).length() > 1) return literal();
            if (is(i, "true") || is(i, "false")) return is(i++, "true");
            if (is(i, "new")) {
                i++;
                boolean pose = is(i, "Pose");
                if (!pose && !is(i, "Vec2")) throw puzzled();
                i++;
                expect("(");
                Num x = number(), y = second(), heading = pose ? second().inDegrees() : null;
                expect(")");
                return parts(new Spot(x, y, heading, null));
            }
            return parts(name());
        }

        private Num literal() {
            String s = code.word(i).replace("_", "");
            int token = i++;
            boolean whole = s.indexOf('.') < 0 && s.indexOf('e') < 0 && s.indexOf('E') < 0;
            char last = Character.toLowerCase(s.charAt(s.length() - 1));
            if (last == 'd' || last == 'f' || last == 'l') {
                s = s.substring(0, s.length() - 1);
                whole &= last == 'l';
            }
            try {
                return new Num(Double.parseDouble(s), whole, code.begin(token), code.end(token), null, null);
            } catch (NumberFormatException e) {
                throw new Puzzled("This page cannot read the number " + code.word(token), token);
            }
        }

        private Object name() {
            int token = i;
            boolean ofThis = is(i, "this") && is(i + 1, ".");
            if (ofThis) i += 2;
            if (!code.isWord(i)) throw puzzled();
            if (beginsPath(i)) return pathAt(i);
            String name = code.word(i++);
            if (is(i, "(")) {
                Object value = look(name, arguments(), token, ofThis, token);
                if (value == null) throw new Puzzled("This page cannot tell what " + name + "(...) returns", token);
                return value;
            }
            String type = typeOf(name, token, ofThis);
            if (type == null || isValue(type)) {
                Object value = look(name, null, token, ofThis, token);
                if (value instanceof Spot && ((Spot) value).heading != null && !is(i, ".")) {
                    Spot s = (Spot) value;
                    return new Spot(s.x, s.y, s.heading, name);
                }
                if (value != null) return value;
            }
            if ("Alliance".equals(type)) return Alliance.RED; // the code is written for red
            if (!is(i, ".") || !code.isWord(i + 1)) throw new Puzzled("This page cannot tell what " + name + " is", token);
            return of(type == null ? name : type, name, token);
        }

        private Found pathAt(int token) {
            Found f = chain(token);
            if (f.path == null) throw new Puzzled(f.problem != null ? f.problem : "This path depends on itself", token);
            while (i < code.size() && code.begin(i) < f.to) i++;
            return f;
        }

        /** What stands in the parentheses of a call. What cannot be followed only matters if it is needed. */
        private List<Object> arguments() {
            List<Object> all = new ArrayList<>();
            for (int[] place : code.arguments(i)) {
                try {
                    all.add(argument(place));
                } catch (Puzzled p) {
                    all.add(p);
                }
            }
            if (code.closing(i) < 0) throw new Puzzled("A parenthesis is missing here", i);
            i = code.closing(i) + 1;
            return all;
        }

        /** Something of a class or of an object, such as {@code Math.PI} or {@code robot.length()}. */
        private Object of(String className, String shown, int token) {
            String what = code.word(i + 1);
            boolean call = is(i + 2, "(");
            i += 2;
            if (!call) {
                Object value;
                switch (className + "." + what) {
                    case "Math.PI": value = Num.radians(Num.calculated(180)); break;
                    case "Pose.ZERO": value = Spot.calculated(Pose.ZERO); break;
                    case "Vec2.ZERO": value = Spot.calculated(Vec2.ZERO); break;
                    case "Biobuzz.WALL": value = Num.calculated(Biobuzz.WALL); break;
                    case "Alliance.RED": value = Alliance.RED; break;
                    case "Alliance.BLUE": value = Alliance.BLUE; break;
                    default: value = member(className, what, null, token);
                }
                if (value instanceof Spot && ((Spot) value).heading != null && !is(i, ".")) {
                    Spot s = (Spot) value;
                    return new Spot(s.x, s.y, s.heading, shown + "." + what);
                }
                if (value != null) return value;
                throw new Puzzled("This page cannot tell what " + shown + "." + what + " is", token);
            }
            Object value;
            switch (className + "." + what) {
                case "Pose.of":
                case "Pose.degrees":
                    i++;
                    value = new Spot(number(), second(), second(), null);
                    break;
                case "Vec2.of":
                    i++;
                    value = new Spot(number(), second(), null, null);
                    break;
                case "Biobuzz.hive":
                    i++;
                    int first = i;
                    Object alliance = expression();
                    if (!(alliance instanceof Alliance)) throw new Puzzled("This page cannot follow this", first);
                    expect(",");
                    first = i;
                    value = Spot.calculated(Biobuzz.hive((Alliance) alliance, truth(expression(), first)));
                    break;
                default:
                    if (className.equals("Math")) {
                        i++;
                        value = math(what, token);
                    } else if ((what.equals("length") || what.equals("width")) && is(i + 1, ")")) {
                        i++;
                        value = Num.calculated(what.equals("length") ? project.length() : project.width());
                    } else {
                        value = member(className, what, arguments(), token);
                        if (value == null) throw new Puzzled("This page cannot tell what " + shown + "." + what + "(...) returns", token);
                        return value;
                    }
            }
            expect(")");
            return value;
        }

        private Num math(String what, int token) {
            Num a = number();
            if (what.equals("toRadians")) return Num.radians(a);
            if (what.equals("toDegrees")) return a.inDegrees();
            boolean two = is(i, ",");
            Num b = two ? second() : a;
            double x = a.value, y = b.value;
            boolean whole = a.whole && b.whole;
            switch (what + (two ? 2 : 1)) {
                case "abs1": return Num.calculated(Math.abs(x)).as(whole);
                case "min2": return Num.calculated(Math.min(x, y)).as(whole);
                case "max2": return Num.calculated(Math.max(x, y)).as(whole);
                case "sqrt1": return Num.calculated(Math.sqrt(x));
                case "hypot2": return Num.calculated(Math.hypot(x, y));
                case "sin1": return Num.calculated(Math.sin(x));
                case "cos1": return Num.calculated(Math.cos(x));
                case "tan1": return Num.calculated(Math.tan(x));
                case "atan1": return Num.calculated(Math.atan(x));
                case "atan22": return Num.calculated(Math.atan2(x, y));
                default: throw new Puzzled("This page cannot follow Math." + what + " here", token);
            }
        }

        /** What comes behind a value: {@code .x}, {@code .end()} and so on. */
        private Object parts(Object value) {
            while (is(i, ".") && code.isWord(i + 1)) {
                int token = i + 1;
                String what = code.word(token);
                boolean call = is(i + 2, "(");
                i += call ? 3 : 2;
                if (value instanceof Alliance && call) {
                    value = partOf((Alliance) value, what, token);
                } else if (value instanceof Found || value instanceof Path) {
                    value = partOf(value instanceof Found ? (Found) value : null, value, call ? what : "", token);
                } else if (value instanceof Spot) {
                    value = partOf((Spot) value, what, call, token);
                } else {
                    throw new Puzzled("This page cannot follow \"" + what + "\" here", token);
                }
                if (call) expect(")");
            }
            return value;
        }

        private Object partOf(Alliance alliance, String what, int token) {
            boolean red = alliance == Alliance.RED; // then nothing changes
            switch (what) {
                case "path":
                case "pose":
                    int first = i;
                    Object value = expression();
                    if (value instanceof Num && what.equals("pose")) value = new Spot((Num) value, second(), second(), null);
                    if (red) return value;
                    if (value instanceof Spot) return Spot.calculated(((Spot) value).pose().rotated());
                    return path(value, first).rotated();
                case "point":
                    Spot point = new Spot(number(), second(), null, null);
                    return red ? point : Spot.calculated(point.point().rotated());
                case "driverFacing":
                    return Num.calculated(alliance.driverFacing());
                default:
                    throw new Puzzled("This page cannot follow \"" + what + "\" here", token);
            }
        }

        private Path path(Object value, int token) {
            if (value instanceof Found) return ((Found) value).path;
            if (value instanceof Path) return (Path) value;
            throw new Puzzled("This page expects a path here", token);
        }

        private Object partOf(Found f, Object value, String what, int token) {
            Path p = path(value, token);
            switch (what) {
                case "end": return f != null ? f.end() : Spot.calculated(p.end());
                case "start": return f != null ? f.start : Spot.calculated(p.start());
                case "rotated": return p.rotated();
                case "mirrored": return p.mirrored();
                case "length": return Num.calculated(p.length());
                default: throw new Puzzled("This page cannot follow \"" + code.word(token) + "\" here", token);
            }
        }

        private Object partOf(Spot s, String what, boolean call, int token) {
            if (!call) {
                if (what.equals("x")) return s.x;
                if (what.equals("y")) return s.y;
                if (what.equals("heading") && s.heading != null) return Num.radians(s.heading);
            } else if (s.heading != null) {
                switch (what) {
                    case "headingDegrees": return s.heading;
                    case "position": return new Spot(s.x, s.y, null, null);
                    case "rotated": return Spot.calculated(s.pose().rotated());
                    case "mirrored": return Spot.calculated(s.pose().mirrored());
                    case "withHeadingDegrees": return new Spot(s.x, s.y, number(), null);
                    case "withPosition": return new Spot(number(), second(), s.heading, null);
                    case "plusLocal": return Spot.calculated(s.pose().plusLocal(spot(true).pose()));
                    default: break;
                }
            } else {
                switch (what) {
                    case "rotated": return Spot.calculated(s.point().rotated());
                    case "mirrored": return Spot.calculated(s.point().mirrored());
                    case "plus": return Spot.calculated(s.point().plus(spot(false).point()));
                    case "minus": return Spot.calculated(s.point().minus(spot(false).point()));
                    case "times": return Spot.calculated(s.point().times(number().value));
                    default: break;
                }
            }
            throw new Puzzled("This page cannot follow \"" + what + "\" here", token);
        }

        private Spot spot(boolean pose) {
            int token = i;
            Object value = expression();
            if (value instanceof Spot && (((Spot) value).heading != null) == pose) return (Spot) value;
            throw new Puzzled("This page expects a " + (pose ? "Pose" : "Vec2") + " here", token);
        }

        // ---- Paths -----------------------------------------------------------------------------------------

        /** Reads {@code Path.from(...)} and everything behind it. */
        void path(Found f) {
            PathBuilder builder = is(i + 2, "after") ? after(f) : from(f);
            expect(")");
            f.addAt = f.to = code.end(i - 1);
            Piece piece = null;
            String facing = "keepHeading";
            Map<Command, Piece> ends = new HashMap<>();
            Map<Command, Action> actions = new HashMap<>();
            while (is(i, ".") && code.isWord(i + 1) && is(i + 2, "(")) {
                Call call = call();
                switch (call.name) {
                    case "build":
                        f.path = builder.build();
                        f.to = call.end();
                        for (PathEvent e : f.path.events()) {
                            if (ends.containsKey(e.command)) ends.get(e.command).distance = e.distance;
                            else if (actions.containsKey(e.command)) actions.get(e.command).distance = e.distance;
                        }
                        for (int k = 0; k < f.pieces.size(); k++) {
                            if (ends.containsValue(f.pieces.get(k))) continue;
                            f.pieces.get(k).distance = k > 0 ? f.pieces.get(k - 1).distance : 0;
                            if (f.warning == null) f.warning = "The robot is already where piece " + (k + 1) + " ends, so that piece does nothing.";
                        }
                        finish(f);
                        return;
                    case "lineTo":
                    case "curveTo":
                    case "through":
                        piece = new Piece();
                        piece.call = call;
                        piece.facing = facing;
                        drive(piece, builder);
                        f.pieces.add(piece);
                        Command end = Commands.nothing(); // tells later where on the path this piece ends
                        try {
                            builder.doAt(1, end);
                            ends.put(end, piece);
                        } catch (IllegalStateException noLength) {
                            // The robot is already there. The path leaves such a piece out.
                        }
                        break;
                    case "doAt":
                        Action action = new Action();
                        action.fraction = number();
                        action.text = is(i, ",") ? text.substring(code.end(i), call.inTo).trim() : "";
                        Command there = Commands.nothing();
                        actions.put(there, action);
                        builder.doAt(action.fraction.value, there);
                        if (piece != null) piece.actions.add(action);
                        break;
                    default:
                        facing = option(call, piece, builder, facing);
                }
                i = tokenAt(call.inTo) + 1;
                f.addAt = f.to = call.end();
                if (piece != null) piece.to = call.end();
            }
            throw new Puzzled(f.pieces.isEmpty() ? "This path has no pieces yet" : "This path does not end with .build()",
                    Math.min(i, code.size() - 1));
        }

        private PathBuilder from(Found f) {
            i += 4;
            int token = i;
            Object value = expression();
            if (value instanceof Spot && ((Spot) value).heading != null) f.start = (Spot) value;
            else f.start = new Spot(number(value, token), second(), second(), null);
            return Path.from(f.start.pose());
        }

        private PathBuilder after(Found f) {
            int first = i;
            i += 4;
            int token = i;
            Object before = expression();
            Path path = path(before, token);
            f.after = "";
            if (before instanceof Found) {
                Found other = (Found) before;
                if (other.name != null) f.after = other.name;
                if (isTurned(first) && isTurned(tokenAt(other.from))) {
                    f.warning = "For blue this starts on the wrong side, because " + (other.name == null ? "the other path" : other.name)
                            + " is already turned around. Write Path.from(...) with the numbers for red.";
                }
                f.start = other.end();
            } else {
                f.start = Spot.calculated(path.end());
            }
            return Path.after(path);
        }

        /** Reads the name and the places of a call, and stops at its first argument. */
        private Call call() {
            Call c = new Call();
            c.dot = code.begin(i);
            c.name = code.word(i + 1);
            c.nameFrom = code.begin(i + 1);
            c.nameTo = code.end(i + 1);
            c.inFrom = code.end(i + 2);
            int close = code.closing(i + 2);
            if (close < 0) throw new Puzzled("A parenthesis is missing here", i + 2);
            c.inTo = code.begin(close);
            for (int[] a : code.arguments(i + 2)) c.arguments.add(new int[] {code.begin(a[0]), code.end(a[1] - 1)});
            i += 3;
            return c;
        }

        private void drive(Piece p, PathBuilder builder) {
            int token = i;
            Object first = expression();
            boolean line = p.call.name.equals("lineTo");
            if (first instanceof Num) {
                Num a = (Num) first, b = second();
                if (line) {
                    p.end = new Spot(a, b, is(i, ",") ? second() : null, null);
                } else {
                    if (p.call.name.equals("through")) throw new Puzzled("through() needs points", token);
                    p.bends.add(new Spot(a, b, null, null));
                    p.end = new Spot(second(), second(), null, null);
                }
            } else if (first instanceof Spot) {
                List<Spot> rest = new ArrayList<>();
                while (is(i, ",")) {
                    i++;
                    rest.add(spot(false));
                }
                if (p.call.name.equals("through")) {
                    p.bends.add((Spot) first);
                    p.bends.addAll(rest);
                    p.end = p.bends.remove(p.bends.size() - 1);
                } else {
                    p.end = (Spot) first;
                    p.bends.addAll(rest);
                    if (line && (p.end.heading == null || !rest.isEmpty())) throw new Puzzled("lineTo() needs a pose or numbers", token);
                }
            } else {
                throw new Puzzled("This page expects a place on the field here", token);
            }
            if (!is(i, ")")) throw puzzled();

            Vec2[] bends = new Vec2[p.bends.size()];
            for (int k = 0; k < bends.length; k++) bends[k] = p.bends.get(k).point();
            if (line) {
                builder.lineTo(p.end.x.value, p.end.y.value);
            } else if (p.call.name.equals("curveTo")) {
                builder.curveTo(p.end.point(), bends);
            } else {
                Vec2[] all = Arrays.copyOf(bends, bends.length + 1);
                all[bends.length] = p.end.point();
                builder.through(all);
            }
            if (p.end.heading != null) {
                builder.turnTo(p.end.heading.value);
                p.facing = "turnTo";
            }
        }

        /** Calls that say how to drive. Returns how the robot faces on the pieces that come next. */
        private String option(Call call, Piece piece, PathBuilder builder, String facing) {
            Num a = is(i, ")") ? null : number();
            Num b = is(i, ",") ? second() : null;
            if (!is(i, ")")) throw puzzled();
            boolean faces = false;
            switch (call.name + (a == null ? 0 : b == null ? 1 : 2)) {
                case "turnTo1":
                    builder.turnTo(a.value);
                    faces = true;
                    break;
                case "faceForward0":
                    builder.faceForward();
                    faces = true;
                    break;
                case "faceBackward0":
                    builder.faceBackward();
                    faces = true;
                    break;
                case "keepHeading0":
                    builder.keepHeading();
                    faces = true;
                    break;
                case "facePoint2":
                    builder.facePoint(a.value, b.value);
                    faces = true;
                    break;
                case "maxSpeed1":
                    builder.maxSpeed(a.value);
                    if (piece != null) {
                        piece.speed = call;
                        piece.limit = a;
                    }
                    break;
                case "fullSpeed0":
                    builder.fullSpeed();
                    break;
                case "gentle1":
                    builder.gentle(a.value);
                    break;
                case "cornerRadius1":
                    builder.cornerRadius(a.value);
                    break;
                case "dontStop0":
                    builder.dontStop();
                    break;
                default:
                    throw new Puzzled("This page does not know ." + call.name + "() with "
                            + (a == null ? "nothing" : b == null ? "one number" : "two numbers") + " in it", tokenAt(call.nameFrom));
            }
            if (!faces) return facing;
            if (piece != null) {
                piece.facing = call.name;
                piece.face = call;
                piece.degrees = call.name.equals("turnTo") ? a : null;
                piece.aim = b == null ? null : new Spot(a, b, null, null);
            }
            return call.name.equals("turnTo") ? facing : call.name; // a turn is for one piece only
        }

        /** Finds the end of the statement that keeps this path. */
        private void finish(Found f) {
            if (f.statementFrom < 0) return;
            int k = tokenAt(f.to - 1) + 1;
            while (is(k, ")")) k++;
            if (is(k, ";")) f.statementTo = code.end(k);
            else f.statementFrom = -1;
        }
    }
}
