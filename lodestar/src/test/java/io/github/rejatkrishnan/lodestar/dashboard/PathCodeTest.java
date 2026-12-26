package io.github.rejatkrishnan.lodestar.dashboard;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.hardware.CodeFolder;
import io.github.rejatkrishnan.lodestar.path.Path;
import java.io.File;
import java.io.FileNotFoundException;
import java.io.IOException;
import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.List;
import org.junit.Test;

/** The path maker reads code as Java does, and knows where every number is written. */
public class PathCodeTest {
    private static final String TESTS = "src/test/java/io/github/rejatkrishnan/lodestar/dashboard/";

    /** Reads a file of this repository. Tests start in the library's folder or in the one around it. */
    static String read(String fromLibrary) throws IOException {
        File f = new File(fromLibrary);
        if (!f.exists()) f = new File("lodestar", fromLibrary);
        if (!f.exists()) throw new FileNotFoundException(f.getPath());
        return new CodeFolder(f.getParentFile()).read(f.getName());
    }

    private static final PathCode.Project PROJECT = new PathCode.Project() {
        @Override
        public String codeOf(String className) {
            try {
                return className.equals("Spots") ? read(TESTS + "Spots.java") : null;
            } catch (IOException e) {
                throw new AssertionError(e);
            }
        }

        @Override
        public double length() {
            return 16;
        }

        @Override
        public double width() {
            return 14;
        }
    };

    private static List<PathCode.Found> paths(String code) {
        return new PathCode(code, PROJECT).paths();
    }

    private static PathCode.Found path(String code) {
        PathCode.Found f = paths(code).get(0);
        assertNull(f.problem, f.problem);
        return f;
    }

    private static PathCode.Found find(List<PathCode.Found> all, String label) {
        for (PathCode.Found f : all) if (f.label.equals(label)) return f;
        throw new AssertionError("no path " + label);
    }

    private static void assertSame(String name, Path java, PathCode.Found found) {
        assertNull(name + ": " + found.problem, found.problem);
        assertEquals(name, java.toString(), found.path.toString());
        assertEquals(name, java.length(), found.path.length(), 1e-9);
        assertEquals(name, java.events().size() + found.pieces.size(), found.path.events().size()); // the page marks the ends of the pieces
        for (int i = 0; i <= 50; i++) {
            assertEquals(name, 0, java.poseAt(i / 50.0).distanceTo(found.path.poseAt(i / 50.0)), 1e-9);
            assertEquals(name, 0, java.poseAt(i / 50.0).headingErrorDegrees(found.path.poseAt(i / 50.0)), 1e-9);
        }
    }

    @Test
    public void readsPathsAsJavaDoes() throws Exception {
        List<PathCode.Found> all = paths(read(TESTS + "SomePaths.java"));
        SomePaths some = new SomePaths();
        int fields = 0;
        for (Field f : SomePaths.class.getDeclaredFields()) {
            if (f.getType() != Path.class) continue;
            assertSame(f.getName(), (Path) f.get(some), find(all, f.getName()));
            fields++;
        }
        assertEquals("shift(...) is the only other one", fields + 1, all.size());
        PathCode.Found shift = find(all, "shift(...)");
        assertSame("the first call of shift", some.aside(), shift);
        assertTrue("says which call it goes by", read(TESTS + "SomePaths.java").split("\n")[shift.calledAt - 1].contains("shift(START, STEP)"));
    }

    @Test
    public void knowsWhereEveryNumberIsWritten() throws Exception {
        String code = read(TESTS + "SomePaths.java");
        List<PathCode.Found> all = paths(code);
        int tried = 0;
        for (int p = 0; p < all.size(); p++) {
            List<PathCode.Num> numbers = numbers(all.get(p));
            for (int k = 0; k < numbers.size(); k++) {
                PathCode.Num n = numbers.get(k);
                if (n.from < 0) continue;
                assertEquals(n.value, Double.parseDouble(code.substring(n.from, n.to).replace("_", "")), 1e-9);
                // Another number in the same place has to show up in the same number of the path.
                double other = n.onlyWhole ? n.value - 1 : n.value * 0.97 - 0.25;
                String changed = code.substring(0, n.from) + (n.onlyWhole ? String.valueOf((int) other) : String.valueOf(other)) + code.substring(n.to);
                assertEquals(other, numbers(paths(changed).get(p)).get(k).value, 1e-9);
                tried++;
            }
        }
        assertTrue("only " + tried, tried > 50);
    }

    private static List<PathCode.Num> numbers(PathCode.Found f) {
        assertNull(f.problem, f.problem);
        List<PathCode.Num> all = new ArrayList<>();
        add(all, f.start);
        for (PathCode.Piece p : f.pieces) {
            add(all, p.end);
            for (PathCode.Spot bend : p.bends) add(all, bend);
            if (p.degrees != null) all.add(p.degrees);
            if (p.aim != null) add(all, p.aim);
            if (p.limit != null) all.add(p.limit);
            for (PathCode.Action a : p.actions) all.add(a.fraction);
        }
        return all;
    }

    private static void add(List<PathCode.Num> all, PathCode.Spot s) {
        all.add(s.x);
        all.add(s.y);
        if (s.heading != null) all.add(s.heading);
    }

    @Test
    public void saysWhatCannotBeChangedAndWhy() {
        PathCode.Found f = path("static final int ROW = -40;\n"
                + "Path p = Path.from(Spots.CORNER).lineTo(20 + 5, ROW).lineTo(robot.length() / 2, 0).build();");
        assertEquals("in another file", "Spots", f.start.x.file);
        assertEquals(-1, f.start.x.from);
        PathCode.Spot first = f.pieces.get(0).end, second = f.pieces.get(1).end;
        assertEquals("calculated", -1, first.x.from);
        assertNull(first.x.file);
        assertEquals(25, first.x.value, 0);
        assertTrue("an int", first.y.onlyWhole && first.y.from > 0);
        assertEquals("the robot's own size", 8, second.x.value, 0);
    }

    @Test
    public void aProblemInOnePathLeavesTheOthersAlone() {
        List<PathCode.Found> all = paths("Path a = Path.from(0, 0, 0).lineTo(sensor.distance(), 10).build();\n"
                + "Path b = Path.from(0, 0, 0)\n    .lineTo(20, 10)\n    .warpTo(3)\n    .build();\n"
                + "Path c = Path.from(0, 0, 0).lineTo(20, 10);\n"
                + "Path d = Path.after(a).lineTo(1, 2).build();\n"
                + "void go() { double x = 5; x += 3; Path e = Path.from(x, 0, 0).lineTo(20, 10).build(); }\n"
                + "/* Path none = Path.from(0, 0, 0).lineTo(1, 1).build(); */ String s = \"Path.from(0, 0, 0)\";\n"
                + "Path f = Path.from(0, 0, 0).lineTo(20, 10).build();\n"
                + "Path g = Path.from(0, 0, 0).lineTo(20, 10");
        assertEquals(7, all.size());
        assertEquals("This page cannot tell what sensor.distance(...) returns", all.get(0).problem);
        assertEquals("This page does not know .warpTo() with one number in it", all.get(1).problem);
        assertEquals(4, all.get(1).problemLine);
        assertEquals("This path does not end with .build()", all.get(2).problem);
        assertEquals("the one before it", "This page cannot tell what sensor.distance(...) returns", all.get(3).problem);
        assertEquals("x changes in the code, so this page cannot tell what it is", all.get(4).problem);
        assertNull(all.get(5).problem);
        assertEquals(20, all.get(5).path.end().x, 1e-9);
        assertEquals("A parenthesis is missing here", all.get(6).problem);
    }

    @Test
    public void aPieceWithoutLengthDoesNothing() {
        String there = "Path.from(60, -40, 180).lineTo(20, -40).lineTo(20, -40)", on = ".lineTo(20, 0).build()";
        PathCode.Found f = path("Path p = " + there + on + ";");
        assertEquals("The robot is already where piece 2 ends, so that piece does nothing.", f.warning);
        assertEquals(Path.from(60, -40, 180).lineTo(20, -40).lineTo(20, 0).build().length(), f.path.length(), 1e-9);
        assertEquals(f.pieces.get(0).distance, f.pieces.get(1).distance, 0);
        assertEquals(f.path.length(), f.pieces.get(2).distance, 1e-9);
        // The library refuses to turn on such a piece, so the page must say so too.
        assertTrue(paths("Path p = " + there + ".turnTo(90)" + on + ";").get(0).problem.startsWith("turnTo() follows a move to where the robot already is"));
    }

    @Test
    public void givesEveryPathANameToFindItBy() {
        String end = "from(0, 0, 0).lineTo(20, 10).build()";
        String[] code = {"final Path a = Path.", ";\nPath b; { b = Path.", "; }\nPath c = alliance.path(Path.", ");\nPath d = near ? shortWay() : Path.",
                ";\nPath e = near ? Path.", " : Path.", ";\nPath go() { return Path.", "; }\nPath go(double x) { if (x > 3) return alliance.path(Path.",
                "); return null; }\nCommand all = sequence(robot.drive.follow(Path.", "));"};
        StringBuilder all = new StringBuilder();
        for (int i = 0; i < code.length; i++) all.append(code[i]).append(i + 1 < code.length ? end : "");
        String[] names = {"a", "b", "c", "d", "e", "line 5", "go()", "go(...)", "line 8"};
        List<PathCode.Found> found = paths(all.toString());
        assertEquals(names.length, found.size());
        for (int i = 0; i < names.length; i++) assertEquals(names[i], found.get(i).label);
        assertEquals("only what a variable keeps can be driven by its name", "[a, b, c, null, null, null, null, null, null]",
                java.util.Arrays.toString(found.stream().map(f -> f.name).toArray()));
    }

    @Test
    public void nothingAPersonTypesBreaksIt() throws Exception {
        String code = read(TESTS + "SomePaths.java");
        for (int i = 0; i < code.length(); i += 7) {
            paths(code.substring(0, i)); // while it is being written
            paths(code.substring(0, i) + code.substring(Math.min(code.length(), i + 5))); // and with something missing
        }
        for (String odd : new String[] {"", " ", "Path.from(", "Path.from()", "Path.after(Path.from(1,2,3))", "\"", "/*", "'", "Path p = p;",
                "Path a = Path.after(b).lineTo(1, 1).build(); Path b = Path.after(a).lineTo(2, 2).build();",
                "Path a() { return Path.from(b(), 0, 0).lineTo(1, 1).build(); } double b() { return b(); }"}) {
            for (PathCode.Found f : paths(odd)) assertNotNull(odd, f.path == null && f.problem == null ? null : f);
        }
    }

    @Test
    public void readsTheBaseAutonomousPrograms() throws Exception {
        for (String name : new String[] {"autos/ClosedSideAuto", "autos/OpenSideAuto", "examples/ExampleAuto"}) {
            List<PathCode.Found> all = paths(read("../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/" + name + ".java"));
            assertTrue(name, !all.isEmpty());
            for (PathCode.Found f : all) assertNull(name + ", " + f.label + ": " + f.problem, f.problem);
        }
    }
}
