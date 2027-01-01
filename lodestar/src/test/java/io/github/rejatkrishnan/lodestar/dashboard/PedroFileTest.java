package io.github.rejatkrishnan.lodestar.dashboard;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.path.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import org.junit.Test;

/** Files of Pedro Pathing's visualizer become the same paths in Lodestar. */
public class PedroFileTest {
    private static final String START = "{'version': '2.0.0', 'startPoint': {'x': 56, 'y': 9, 'headingDeg': 90}, 'lines': [";

    private static Map<?, ?> read(String file, String code) {
        return (Map<?, ?>) JsonReader.read(PedroFile.read(file.replace('\'', '"'), "red close.pp", code));
    }

    private static String line(String id, String name, double x, double y, String more) {
        return "{'kind': 'atomic', 'id': '" + id + "', 'name': '" + name + "', 'endPoint': {'x': " + x + ", 'y': " + y + "}, " + more + "}";
    }

    private static String bends(double... at) {
        StringBuilder s = new StringBuilder("'controlPoints': [");
        for (int i = 0; i < at.length; i += 2) s.append(i > 0 ? ", " : "").append("{'x': " + at[i] + ", 'y': " + at[i + 1] + "}");
        return s.append("]").toString();
    }

    private static final String FORWARD = ", 'heading': {'type': 'tangential', 'reverse': false}";
    private static final String BACKWARD = ", 'heading': {'type': 'tangential', 'reverse': true}";

    private static String linear(double start, double end) {
        return ", 'heading': {'type': 'linear', 'startDeg': " + start + ", 'endDeg': " + end + "}";
    }

    private static String constant(double degrees) {
        return ", 'heading': {'type': 'constant', 'degrees': " + degrees + "}";
    }

    /** All paths in the program that the page shows. */
    private static List<Path> paths(Map<?, ?> answer) {
        List<Path> all = new ArrayList<>();
        List<PathCode.Found> found = new PathCode((String) answer.get("program"), new PathCode.Project() {
            @Override
            public String codeOf(String className) {
                return null;
            }

            @Override
            public double length() {
                return 18;
            }

            @Override
            public double width() {
                return 18;
            }
        }).paths();
        for (PathCode.Found f : found) {
            assertNull(f.label + ": " + f.problem, f.problem);
            assertNull(f.label + ": " + f.warning, f.warning);
            all.add(f.path);
        }
        assertEquals(((List<?>) answer.get("paths")).size(), all.size());
        return all;
    }

    /** Where Pedro counts this, in the numbers of this library. */
    private static Pose pedro(double x, double y, double heading) {
        return Pose.of(70.75 - y, x - 70.75, heading + 90);
    }

    private static void assertPose(String what, Pose expected, Pose is) {
        assertEquals(what, 0, expected.distanceTo(is), 0.02);
        assertEquals(what, 0, expected.headingErrorDegrees(is), 0.1);
    }

    /** A Bezier curve through the numbers of Pedro: x and y, over and over. */
    private static Vec2 bezier(double t, double... p) {
        double[] w = p.clone();
        for (int n = p.length / 2 - 1; n > 0; n--) for (int i = 0; i < 2 * n; i++) w[i] += (w[i + 2] - w[i]) * t;
        return pedro(w[0], w[1], 0).position();
    }

    /** The pose on this path that is closest to a point. */
    private static Pose next(Path path, Vec2 to) {
        Pose best = path.start();
        for (double s = 0; s <= 1; s += 0.01 / path.length()) {
            Pose p = path.poseAt(s);
            if (p.position().distanceTo(to) < best.position().distanceTo(to)) best = p;
        }
        return best;
    }

    private static void assertSameCurve(String what, Path path, double... pedro) {
        for (int i = 0; i <= 50; i++) {
            Vec2 there = bezier(i / 50.0, pedro);
            assertEquals(what + " at " + 2 * i + " percent", 0, next(path, there).position().distanceTo(there), 0.03);
        }
    }

    @Test
    public void makesTheSameCurves() {
        Map<?, ?> answer = read(START
                + line("a", "Drive out", 56, 36, bends() + constant(90)) + ", "
                + line("b", "", 84, 60, bends(56, 60) + FORWARD) + ", "
                + line("c", "To row", 120, 84, bends(84, 90, 100, 100) + BACKWARD) + ", "
                + line("d", "to row", 100, 36, bends(130, 70, 128, 50, 110, 30) + linear(70, 180)) + ", "
                + line("e", "return", 40, 24, "'controlPoints': [], 'throughPoints': [{'x': 84, 'y': 40}, {'x': 60, 'y': 20}]" + FORWARD)
                + "]}", "");
        List<Path> all = paths(answer);
        assertEquals(5, all.size());
        assertPose("start", pedro(56, 9, 90), all.get(0).start());
        assertPose("keeps its heading", pedro(56, 36, 90), all.get(0).end());
        assertSameCurve("line", all.get(0), 56, 9, 56, 36);
        assertSameCurve("one bend", all.get(1), 56, 36, 56, 60, 84, 60);
        assertPose("faces along the curve", pedro(84, 60, 0), all.get(1).end());
        assertSameCurve("two bends", all.get(2), 84, 60, 84, 90, 100, 100, 120, 84);
        assertPose("faces back along the curve", pedro(120, 84, Math.toDegrees(Math.atan2(-16, 20)) + 180), all.get(2).end());
        assertSameCurve("three bends", all.get(3), 120, 84, 130, 70, 128, 50, 110, 30, 100, 36);
        assertPose("turns", pedro(100, 36, 180), all.get(3).end());
        for (double[] p : new double[][] {{100, 36}, {84, 40}, {60, 20}, {40, 24}}) {
            Vec2 there = pedro(p[0], p[1], 0).position();
            assertEquals("passes its points", 0, next(all.get(4), there).position().distanceTo(there), 0.03);
        }

        List<?> names = (List<?>) answer.get("paths");
        String[] expected = {"driveOut", "path2", "toRow", "toRow2", "returnPath"};
        for (int i = 0; i < 5; i++) assertEquals(expected[i], ((Map<?, ?>) names.get(i)).get("name"));
        String program = (String) answer.get("program");
        assertTrue(program, program.contains("public class RedClose extends LodestarAuto {"));
        assertTrue(program, program.contains("@Autonomous(name = \"red close\")"));
        assertTrue(program, program.contains("import io.github.rejatkrishnan.lodestar.geometry.Vec2;"));
        assertTrue(program, program.contains("return driveOut.start();"));
    }

    @Test
    public void waitsAndTurnsWhereThePedroRobotDoes() {
        Map<?, ?> answer = read(START
                + line("a", "Score", 56, 36, bends() + linear(90, 180)) + ", "
                + line("b", "Turn", 56, 36, bends() + linear(180, 45)) + ", "
                + line("c", "Collect", 30, 36, bends() + constant(45)) + "], "
                + "'sequence': [{'kind': 'path', 'lineId': 'a'}, {'kind': 'wait', 'id': 'w', 'name': 'Launch */ 3', 'durationMs': 1250}, "
                + "{'kind': 'path', 'lineId': 'b'}, {'kind': 'path', 'lineId': 'c'}, {'kind': 'wait', 'id': 'v', 'name': '', 'durationMs': 500}]}", "");
        assertEquals("sequence(\n        robot.drive.follow(score),\n        waitSeconds(1.25), // Launch 3\n        robot.drive.turnTo(135),\n"
                + "        robot.drive.follow(collect),\n        waitSeconds(0.5));", answer.get("steps"));
        List<Path> all = paths(answer);
        assertEquals(2, all.size());
        assertPose("after the turn", pedro(56, 36, 45), all.get(1).start());
        assertPose("end", pedro(30, 36, 45), all.get(1).end());
    }

    @Test
    public void aGroupIsOnePath() {
        String inside = line("a", "", 60, 84, bends(60, 60) + FORWARD) + ", " + line("b", "", 84, 108, bends(60, 100, 70, 110) + BACKWARD);
        String group = "{'kind': 'compound', 'id': 'g', 'name': 'Sweep', 'segments': [" + inside + "]";
        String start = "{'startPoint': {'x': 36, 'y': 60, 'headingDeg': 0}, 'lines': [";

        List<Path> each = paths(read(start + group + "}]}", ""));
        assertEquals(1, each.size());
        assertPose("each line has its own heading", pedro(84, 108, Math.toDegrees(Math.atan2(-2, 14)) + 180), each.get(0).end());

        Map<?, ?> turning = read(start + group + linear(0, 90) + "}]}", "");
        List<Path> one = paths(turning);
        assertEquals(1, one.size());
        assertPose("turns over the whole group", pedro(84, 108, 90), one.get(0).end());
        Pose middle = next(one.get(0), pedro(60, 84, 0).position());
        assertEquals("half of the way, half of the turn", 90 + 45, middle.headingDegrees(), 8);

        Map<?, ?> stops = read(start + group + linear(0, 90) + "}], 'sequence': [{'kind': 'path', 'lineId': 'a'}, "
                + "{'kind': 'wait', 'id': 'w', 'name': '', 'durationMs': 1000}, {'kind': 'path', 'lineId': 'b'}]}", "");
        assertEquals("sequence(\n        robot.drive.follow(sweep),\n        waitSeconds(1),\n        robot.drive.follow(sweep2));", stops.get("steps"));
        assertPose("also with a stop in it", pedro(84, 108, 90), paths(stops).get(1).end());
    }

    @Test
    public void splitsALineWhereItsHeadingHasAnotherRule() {
        String rules = ", 'heading': {'type': 'piecewise', 'piecewiseHeading': {'segments': ["
                + "{'startProgress': 0, 'endProgress': 0.4, 'interpolationType': 'linear', 'parameters': {'startDeg': 90, 'endDeg': 0}}, "
                + "{'startProgress': 0.4, 'endProgress': 0.7, 'interpolationType': 'facing-point', 'parameters': {'point': {'x': 132, 'y': 132}}}, "
                + "{'startProgress': 0.7, 'endProgress': 1, 'interpolationType': 'constant', 'parameters': {'degrees': 45}}]}}";
        List<Path> straight = paths(read(START + line("a", "", 56, 109, bends() + rules) + "]}", ""));
        Path p = straight.get(0);
        assertEquals(100, p.length(), 0.05);
        assertEquals("half of the first turn", 90 + 45, p.poseAt(0.2).headingDegrees(), 1);
        Pose later = p.poseAt(0.6);
        assertEquals("faces the point", 0, Math.toDegrees(later.angleTo(pedro(132, 132, 0).position()) - later.heading), 0.5);
        assertPose("end", pedro(56, 109, 45), p.end());

        Path curve = paths(read(START + line("a", "", 120, 72, bends(20, 60, 70, 130, 110, 90) + rules) + "]}", "")).get(0);
        assertSameCurve("in three parts", curve, 56, 9, 20, 60, 70, 130, 110, 90, 120, 72);
        assertPose("its end", pedro(120, 72, 45), curve.end());
    }

    @Test
    public void readsOlderFiles() {
        Map<?, ?> answer = read("{'startPoint': {'x': 8, 'y': 64, 'heading': 'linear', 'startDeg': 90, 'endDeg': 180}, 'lines': ["
                + "{'endPoint': {'x': 40, 'y': 64, 'heading': 'linear', 'startDeg': 90, 'endDeg': 180}, 'controlPoints': [], "
                + "'waitAfter': {'name': 'Score', 'durationMs': 500}}, "
                + "{'endPoint': {'x': 60, 'y': 100, 'heading': 'tangential', 'reverse': true}, 'controlPoints': [{'x': 60, 'y': 64}]}]}", "");
        List<Path> all = paths(answer);
        assertPose("start", pedro(8, 64, 90), all.get(0).start());
        assertPose("first", pedro(40, 64, 180), all.get(0).end());
        assertPose("second", pedro(60, 100, -90), all.get(1).end());
        assertTrue((String) answer.get("steps"), ((String) answer.get("steps")).contains("waitSeconds(0.5), // Score"));

        Path forward = paths(read("{'startPoint': {'x': 8, 'y': 64, 'heading': 'tangential'}, 'lines': ["
                + "{'endPoint': {'x': 40, 'y': 96, 'heading': 'tangential'}, 'controlPoints': []}]}", "")).get(0);
        assertPose("faces along its first line", pedro(8, 64, 45), forward.start());
    }

    @Test
    public void saysWhatIsDifferent() {
        String file = START + line("a", "Away", 56, 36, bends() + linear(90, 90)) + ", " + line("b", "Side", 20, 36, bends() + constant(180)) + "]}";
        List<?> all = (List<?>) read(file, "").get("paths");
        assertEquals("", ((Map<?, ?>) all.get(0)).get("comment"));
        assertEquals("// In Pedro, the robot turns to -90 degrees at once. Here it turns on the way.\n", ((Map<?, ?>) all.get(1)).get("comment"));
    }

    @Test
    public void takesNamesThatTheProgramDoesNotHaveYet() {
        String file = START + line("a", "Score", 56, 36, bends() + linear(90, 90)) + ", " + line("b", "", 20, 36, bends() + linear(90, 90)) + "]}";
        List<?> all = (List<?>) read(file, "Path score = Path.from(0, 0, 0).lineTo(9, 9).build();\nint path2 = 3;").get("paths");
        assertEquals("score2", ((Map<?, ?>) all.get(0)).get("name"));
        assertEquals("path2_2", ((Map<?, ?>) all.get(1)).get("name"));
        assertTrue(((String) ((Map<?, ?>) all.get(1)).get("code")).startsWith("Path.after(score2)\n"));
    }

    @Test
    public void refusesOtherFiles() {
        for (String wrong : new String[] {"", "hello", "{", "[1, 2", "{'a': }", "{'a': 1} 2", "[1]", "{'startPoint': {'x': 1, 'y': 2}}", "{'lines': []}",
                START + "]}", "{'text': 'never ends}", "{'a': '\\u12'}", "-"}) {
            try {
                read(wrong, "");
                fail("took " + wrong);
            } catch (IllegalArgumentException e) {
                assertFalse(e.getMessage(), e.getMessage().isEmpty());
            }
        }
        StringBuilder deep = new StringBuilder();
        for (int i = 0; i < 100000; i++) deep.append('[');
        try {
            read(deep.toString(), "");
            fail();
        } catch (IllegalArgumentException e) {
            assertTrue(e.getMessage(), e.getMessage().contains("no JSON"));
        }
    }

    @Test
    public void readsEveryKindOfJson() {
        Map<?, ?> all = (Map<?, ?>) JsonReader.read("\uFEFF { \"a\" : [ 1, -2.5e3 , true, false, null, \"x\\n\\u00e4\\\"\\/\" , {} , [] ] }\n");
        List<?> list = (List<?>) all.get("a");
        assertEquals(8, list.size());
        assertEquals(1.0, list.get(0));
        assertEquals(-2500.0, list.get(1));
        assertEquals(true, list.get(2));
        assertEquals(false, list.get(3));
        assertNull(list.get(4));
        assertEquals("x\n\u00e4\"/", list.get(5));
    }
}
