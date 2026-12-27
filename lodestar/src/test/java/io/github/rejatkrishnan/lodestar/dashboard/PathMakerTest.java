package io.github.rejatkrishnan.lodestar.dashboard;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.List;
import java.util.Map;
import org.junit.Test;

/** What the page of the path maker is told about a piece of code. */
public class PathMakerTest {
    private static final String TWO_PATHS = "Pose ROW = Pose.of(30, -45, -90);\n"
            + "Path toRow = Path.from(60, -40, 180).lineTo(ROW).build();\n"
            + "Path toLaunch = Path.after(toRow).curveTo(10, -60, -30, -40).turnTo(45).doAt(0.5, spinUp()).build();\n";

    @SuppressWarnings("unchecked")
    static <T> T get(Object from, String... keys) {
        for (String key : keys) {
            from = from instanceof List ? ((List<Object>) from).get(Integer.parseInt(key)) : ((Map<String, Object>) from).get(key);
        }
        return (T) from;
    }

    private static Object look(String code, LodestarRobot robot) {
        return ReadJson.read(PathMaker.look(code, "", robot, null, null));
    }

    /** What is said about the only path in the code. */
    private static Object only(String path, LodestarRobot robot) {
        return get(look("Path p = " + path + ";", robot), "paths", "0");
    }

    private static List<Object> touches(String path) {
        return get(only(path, new TestRobot(false, false)), "touches");
    }

    @Test
    public void tellsThePageAboutEveryPath() {
        Object all = look(TWO_PATHS, new TestRobot(false, false));
        assertEquals("BIOBUZZ 2026-27", get(all, "game"));
        assertEquals("a typical robot, because yours is not tuned yet", get(all, "robot", "whose"));
        assertEquals(2, PathMakerTest.<List<Object>>get(all, "paths").size());
        Object row = get(all, "paths", "0"), launch = get(all, "paths", "1");
        assertEquals("toRow", get(row, "label"));
        assertEquals("toRow", get(launch, "after"));
        assertEquals("ROW", get(row, "pieces", "0", "end", "name"));
        assertEquals("curveTo", get(launch, "pieces", "0", "kind"));
        assertEquals("spinUp()", get(launch, "pieces", "0", "actions", "0", "text"));
        double half = PathMakerTest.<Double>get(launch, "length") / 2;
        assertEquals(half, PathMakerTest.<Double>get(launch, "pieces", "0", "actions", "0", "at"), 0.01);
        double from = get(row, "pieces", "0", "end", "x", "1"), to = get(row, "pieces", "0", "end", "x", "2");
        assertEquals("30", TWO_PATHS.substring((int) from, (int) to));

        List<Double> way = get(launch, "way");
        assertEquals("inches, x, y, heading and seconds", 0, way.size() % 5);
        int last = way.size() - 5;
        assertEquals(30, way.get(1), 1e-3);
        assertEquals(-45, way.get(2), 1e-3);
        assertEquals(PathMakerTest.<Double>get(launch, "length"), way.get(last), 1e-3);
        assertEquals(-30, way.get(last + 1), 1e-3);
        assertEquals(-40, way.get(last + 2), 1e-3);
        assertEquals(Math.toRadians(45), way.get(last + 3), 1e-3);
        for (int i = 5; i < way.size(); i += 5) assertTrue(way.get(i) >= way.get(i - 5) && way.get(i + 4) >= way.get(i - 1));
    }

    @Test
    public void saysWhatIsWrongWithAPath() {
        Object p = only("Path.from(0, 0, 0)\n.lineTo(sensor.distance(), 0).build()", null);
        assertEquals("This page cannot tell what sensor.distance(...) returns", get(p, "problem"));
        assertEquals(2, PathMakerTest.<Double>get(p, "problemLine"), 0);
        assertNull(get(p, "way"));
        assertTrue(PathMaker.hasPaths(TWO_PATHS));
        assertFalse(PathMaker.hasPaths("class Robot {}"));
        assertFalse(PathMaker.hasPaths(null));
    }

    @Test
    public void warnsAboutWhatTheRobotWouldTouch() {
        // The test robot is 18 by 18 inches.
        assertEquals("nothing in the way", 0, touches("Path.from(-61.6, -45, 0).lineTo(40, -45).build()").size());
        assertEquals("through under the HIVE", 0, touches("Path.from(-61.6, 0, 0).lineTo(61.6, 0).build()").size());
        List<Object> hive = touches("Path.from(-61, -20, 0).lineTo(-29.5, -20).lineTo(0, -20).build()");
        assertEquals("It would touch the HIVE frame", get(hive, "0", "text"));
        assertTrue(get(hive, "0", "bad"));
        assertTrue("from -28.5 on", PathMakerTest.<Double>get(hive, "0", "seconds") > 0.7);
        List<Object> close = touches("Path.from(-29, -40, 0).lineTo(-29, 40).build()");
        assertEquals("It passes the HIVE frame with less than an inch to spare", get(close, "0", "text"));
        assertFalse(get(close, "0", "bad"));
        List<Object> wall = touches("Path.from(0, -45, 0).lineTo(55, -45).lineTo(63.7, -45).build()");
        assertEquals("It would be 2.0 in inside of the wall", get(wall, "0", "text"));
        List<Object> corner = touches("Path.from(61.5, 0, 180).lineTo(61.5, 15).turnTo(135).build()");
        assertEquals("only while it turns", "It would be 3.6 in inside of the wall", get(corner, "0", "text"));
    }

    /** Teams with FTC Blocks begin with these. */
    @Test
    public void thePathsOfThisSeasonTouchNothing() {
        List<Object> all = get(look(new Biobuzz().pathsForBlocks(), new TestRobot(false, false)), "paths");
        assertEquals(8, all.size());
        for (Object each : all) {
            assertNull(get(each, "label"), get(each, "problem"));
            for (Object touch : PathMakerTest.<List<Object>>get(each, "touches")) assertFalse(get(each, "label") + ": " + get(touch, "text"), get(touch, "bad"));
        }
    }

    @Test
    public void theTimesAreThoseOfTheRobot() {
        String[] paths = {"Path.from(-60, -45, 0).lineTo(20, -45).build()", "Path.from(-60, -45, 0).lineTo(-52, -45).build()",
                "Path.from(-60, -45, 0).curveTo(-20, -45, -20, 20).turnTo(90).maxSpeed(30).build()",
                "Path.from(-60, -45, 0).lineTo(-20, -45).lineTo(-40, -45).lineTo(-40, 0).faceForward().build()"};
        for (String path : paths) {
            SimHardware hardware = new SimHardware(new SimConfig(), 1);
            hardware.saveCalibration(TestRobot.tunedOnce());
            hardware.place(Pose.of(-60, -45, 0));
            TestRobot robot = new TestRobot(false, false);
            robot.connect(hardware);
            robot.drive.setPose(Pose.of(-60, -45, 0));
            double expected = get(only(path, robot), "seconds");
            assertEquals("your robot", get(look(path, robot), "robot", "whose"));
            Path p = new PathCode("Path p = " + path + ";", null).paths().get(0).path;
            robot.run(robot.drive.follow(p));
            double began = hardware.sim.seconds();
            do {
                robot.loop();
                hardware.advance(0.01);
            } while (!robot.drive.follower().isDone());
            assertEquals(path, hardware.sim.seconds() - began, expected, 0.15);
        }
    }
}
