package io.github.rejatkrishnan.lodestar.dashboard;

import static io.github.rejatkrishnan.lodestar.command.Commands.sequence;
import static io.github.rejatkrishnan.lodestar.command.Commands.waitSeconds;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.Roller;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.season.Teleport;
import io.github.rejatkrishnan.lodestar.sim.MemoryLogs;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.Collections;
import java.util.List;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import org.junit.Test;

/** What the page is told that shows the last runs. */
public class RunPageTest {
    private static final Pose START = Pose.of(48, -48, 90);

    private static class Robot extends TestRobot {
        final Flywheel launcher = add(new Flywheel("launcher"));

        Robot() {
            super(false, false);
            size(16, 15);
        }
    }

    /** Drives a little path, waits a moment, and gets stopped before the end. */
    private static MemoryLogs drive() {
        SimHardware hardware = new SimHardware(new SimConfig(), 1);
        MemoryLogs logs = new MemoryLogs(5);
        hardware.logs = logs;
        hardware.saveCalibration(TestRobot.tunedOnce());
        Dashboard.showOpMode("RED \"far\" side");
        Robot robot = new Robot();
        robot.connect(hardware);
        hardware.place(START);
        for (int i = 0; i < 900 && !robot.loopBeforeStart(true); i++) hardware.advance(0.01);
        robot.drive.setPose(START);
        robot.started(true);
        Command plan = sequence(robot.drive.follow(Path.from(START).lineTo(48, -20).build()), robot.launcher.spinUp(3000),
                waitSeconds(9).named("wait for a \"friend\"")).named("plan");
        robot.run(plan);
        for (int i = 0; i < 400; i++) {
            robot.loop();
            hardware.advance(0.01);
        }
        robot.close();
        return logs;
    }

    @SuppressWarnings("unchecked")
    private static <T> T get(Object from, Object... keys) {
        for (Object key : keys) {
            from = from instanceof List ? ((List<Object>) from).get((Integer) key) : ((Map<String, Object>) from).get(key);
        }
        return (T) from;
    }

    private static int row(Object from, Object... keys) {
        return RunPageTest.<Double>get(from, keys).intValue();
    }

    @Test
    public void tellsThePageAboutARun() throws Server.Refused {
        MemoryLogs logs = drive();
        List<String> names = RunPage.names(logs);
        assertEquals(1, names.size());
        assertTrue(names.get(0), names.get(0).endsWith("-RED-far-side-run"));
        String log = RunPage.read(logs, names.get(0));
        String[] lines = log.split("\n");

        Object all = ReadJson.read(RunPage.look(log, new Biobuzz()));
        assertEquals("RED 'far' side", get(all, "opMode"));
        assertEquals("BIOBUZZ 2026-27", get(all, "game"));
        assertTrue(RunPageTest.<List<Object>>get(all, "field").size() > 5);
        assertEquals(16, RunPageTest.<Double>get(all, "length"), 0);
        // The page finds everything by the row of the log.
        assertEquals(lines.length - 1, row(all, "rows"));
        assertTrue(lines[1 + row(all, "start")].contains("START"));
        assertEquals("launcher", get(all, "parts", 0, "name"));
        assertEquals("wheel", get(all, "parts", 0, "kind"));

        assertEquals("plan", get(all, "spans", row(all, "plan"), "what"));
        Object drive = get(all, "drives", 0), command = get(all, "spans", row(drive, "span"));
        assertEquals("drive", get(command, "lane"));
        assertEquals("done", get(command, "how"));
        assertTrue(lines[1 + row(command, "from")].contains("begin [drive] follow Path"));
        assertTrue(lines[1 + row(command, "to")].contains("done [drive] follow Path"));
        assertEquals(28, RunPageTest.<Double>get(drive, "inches"), 0.1);
        assertTrue(RunPageTest.<Double>get(drive, "missed") < 0.5);
        assertEquals(1, RunPageTest.<List<Object>>get(all, "findings").size());
        assertEquals("note", get(all, "findings", 0, "kind"));
        assertEquals("This was not finished: wait for a 'friend'.", get(all, "findings", 0, "advice"));
        assertTrue(row(all, "findings", 0, "places", 0, 0) > row(command, "to"));
        assertEquals(row(all, "last"), row(all, "findings", 0, "places", 0, 1));

        // The launcher got to its speed, but no ball came.
        assertEquals("", get(all, "launcher"));
        assertEquals(0, RunPageTest.<List<Object>>get(all, "launches").size());

        // It also works where nobody knows the game.
        assertNull(get(ReadJson.read(RunPage.look(log, null)), "game"));
    }

    @Test
    public void tellsThePageAboutEachLaunchedBall() throws Server.Refused {
        SimHardware hardware = new SimHardware(new SimConfig(), 1);
        MemoryLogs logs = new MemoryLogs(5);
        hardware.logs = logs;
        hardware.saveCalibration(TestRobot.tunedOnce());
        Robot robot = new Robot();
        robot.connect(hardware);
        hardware.place(START);
        hardware.simMotor("launcher").timeConstant = 0.7;
        for (int i = 0; i < 900 && !robot.loopBeforeStart(true); i++) hardware.advance(0.01);
        robot.started(true);
        robot.run(robot.launcher.spin(3000));
        for (int i = 0; i < 500; i++) {
            if (i == 300 || i == 360) hardware.simMotor("launcher").disturb(0.08);
            robot.loop();
            hardware.advance(0.01);
        }
        robot.close();

        String log = RunPage.read(logs, RunPage.names(logs).get(0));
        Object all = ReadJson.read(RunPage.look(log, null));
        assertEquals("launcher", get(all, "launcher"));
        assertEquals("One place", 1, RunPageTest.<List<Object>>get(all, "launches").size());
        assertEquals("Two balls", 2, RunPageTest.<List<Object>>get(all, "launches", 0).size());
        String[] lines = log.split("\n");
        for (int i = 0; i < 2; i++) {
            Object ball = get(all, "launches", 0, i);
            assertEquals(3 + 0.6 * i, secondsIn(lines, row(ball, "row")) - secondsIn(lines, row(all, "start")), 0.05);
            assertTrue(row(ball, "to") > row(ball, "row"));
            assertEquals(3000, RunPageTest.<Double>get(ball, "goal"), 1);
            assertEquals(3000, RunPageTest.<Double>get(ball, "rpm"), 30);
            assertEquals(240, RunPageTest.<Double>get(ball, "lost"), 80);
            assertEquals(0.1, RunPageTest.<Double>get(ball, "back"), 0.1);
        }
    }

    /** When the robot wrote down this row. */
    private static double secondsIn(String[] lines, int row) {
        return Double.parseDouble(lines[1 + row].split(",")[0]);
    }

    /** Collects by hand, and lets the robot drive to its launch place and launch. */
    private static final class Rounds extends Robot {
        final Roller intake = add(new Roller("intake"));
        private final SimHardware hardware = new SimHardware(new SimConfig(), 1);
        private Teleport teleport;

        Rounds begins() {
            hardware.logs = new MemoryLogs(5);
            hardware.saveCalibration(TestRobot.tunedOnce());
            connect(hardware);
            hardware.matchMechanisms(this);
            hardware.place(START);
            while (!loopBeforeStart(true)) hardware.advance(0.01);
            drive.setPose(START);
            teleport = new Teleport(this, Alliance.RED);
            started(false);
            return this;
        }

        void goesOn(double seconds) {
            for (int i = 0; i < Math.round(100 * seconds); i++) {
                loop();
                hardware.advance(0.01);
            }
        }

        void standsAt(Pose place) {
            hardware.place(place);
            drive.setPose(place);
        }

        /** Drives there from a place and launches. Returns how many seconds it drove, and how many it launched. */
        double[] trip(Pose from) {
            standsAt(from);
            double far = teleport.launchPlace().distanceTo(teleport.opening()); // it may launch from anywhere around the opening, equally far away
            double began = hardware.sim.seconds(), there = 0;
            Command trip = teleport.aggressive();
            run(trip);
            do {
                goesOn(0.01);
                boolean isThere = Math.abs(drive.pose().distanceTo(teleport.opening()) - far) < 0.5 && drive.velocity().speed() < 1;
                if (there == 0 && isThere) there = hardware.sim.seconds();
            } while (trip.isRunning());
            return new double[] {there - began, hardware.sim.seconds() - there};
        }

        /** Stops, and returns its log. */
        String log() {
            close();
            return hardware.logs.read(hardware.logs.names().get(0));
        }
    }

    /** What the time of a round goes into: picking up balls, driving to the launch place, and launching. */
    @Test
    public void tellsThePageHowLongEachRoundTook() throws Server.Refused {
        Rounds robot = new Rounds().begins();
        double[][] took = new double[3][];
        Pose[] from = {START, Pose.of(48, 40, 90), Pose.of(-10, 50, 0)};
        double[] picks = {2, 3, 4.5};
        for (int i = 0; i < 3; i++) {
            robot.goesOn(i == 1 ? 1 : picks[i]);
            if (i == 1) { // the driver takes over on the way, and picks up another ball
                robot.standsAt(from[2]);
                Command trip = robot.teleport.safe();
                robot.run(trip);
                robot.goesOn(0.5);
                robot.scheduler().cancel(trip);
                robot.goesOn(1.5);
            }
            took[i] = robot.trip(from[i]);
            if (i == 1) { // one ball is still in there, so the driver presses again
                robot.goesOn(0.4);
                double[] again = robot.trip(robot.drive.pose());
                took[i][1] += 0.4 + again[0] + again[1];
            }
        }
        robot.goesOn(1);
        Object all = ReadJson.read(RunPage.look(robot.log(), new Biobuzz()));
        List<Object> rounds = get(all, "rounds");
        assertEquals(3, rounds.size());
        for (int i = 0; i < 3; i++) {
            double begins = seconds(all, "rounds", i, "from"), sets = seconds(all, "rounds", i, "setsOut"), ends = seconds(all, "rounds", i, "to");
            double drives = get(all, "rounds", i, "drives");
            assertEquals("picks up balls, round " + i, picks[i], sets - begins, 0.05);
            assertEquals("drives, round " + i, took[i][0], drives, 0.25);
            assertEquals("launches, round " + i, took[i][1], ends - sets - drives, 0.25);
            if (i > 0) assertEquals(row(all, "rounds", i - 1, "to"), row(all, "rounds", i, "from"));
        }
    }

    /** The Driver Station also says it at the next INIT, but only about the last run, and not about a single round. */
    @Test
    public void theDriverStationSaysItToo() {
        Rounds one = new Rounds().begins();
        one.trip(START);
        one.log();
        assertNull(LastRun.rounds());

        Rounds robot = new Rounds().begins();
        double picks = 0, drives = 0, launches = 0;
        for (Pose from : new Pose[] {START, Pose.of(-10, 50, 0)}) {
            robot.goesOn(2);
            double[] took = robot.trip(from);
            picks += 1;
            drives += took[0] / 2;
            launches += took[1] / 2;
        }
        robot.log();
        Matcher said = Pattern.compile("2 rounds, ([0-9.]+) s each: ([0-9.]+) picking up balls, ([0-9.]+) driving to the launch place and ([0-9.]+)"
                + " launching. The best one took ([0-9.]+) s.").matcher(LastRun.rounds());
        assertTrue(LastRun.rounds(), said.matches());
        double[] expected = {picks + drives + launches, picks, drives, launches};
        for (int i = 0; i < 4; i++) assertEquals(LastRun.rounds(), expected[i], Double.parseDouble(said.group(i + 1)), 0.25);
        assertTrue(LastRun.rounds(), Double.parseDouble(said.group(5)) < expected[0] - 0.3);
        drive();
        assertNull(LastRun.rounds());
    }

    /** A robot that has not been in driver control has no rounds. If the beginning of a long run is lost, nobody knows when the first one began. */
    @Test
    public void onlyCountsWholeRounds() throws Server.Refused {
        MemoryLogs auto = drive();
        assertEquals(Collections.emptyList(), rounds(auto.read(auto.names().get(0))));
        Rounds robot = new Rounds().begins();
        for (int i = 0; i < 2; i++) {
            robot.goesOn(1);
            robot.trip(START);
        }
        String log = robot.log(), title = log.substring(0, log.indexOf('\n') + 1);
        assertEquals(2, rounds(log).size());
        assertEquals(1, rounds(title + log.substring(log.indexOf('\n', log.indexOf("START")) + 1)).size());
    }

    private static List<Object> rounds(String log) throws Server.Refused {
        return get(ReadJson.read(RunPage.look(log, null)), "rounds");
    }

    /** When something was, by the row that the page is told. In these runs, each loop takes 10 ms. */
    private static double seconds(Object all, Object... keys) {
        return 0.01 * row(all, keys);
    }

    @Test
    public void showsOnlyRunsThatAreStillThere() throws Server.Refused {
        MemoryLogs logs = new MemoryLogs(5);
        logs.save("tune", "", out -> out.append("volts,speed\n"));
        logs.save("run", "RED", out -> out.append("seconds,x\n"));
        assertEquals(2, logs.names().size());
        assertEquals(1, RunPage.names(logs).size());
        assertEquals("seconds,x\n", RunPage.read(logs, RunPage.names(logs).get(0)));
        for (String gone : new String[] {logs.names().get(1), "2026-12-23-10-28-11-RED-run", "../../secrets", ""}) {
            refuses("This run is not kept any more.", () -> RunPage.read(logs, gone));
        }
        // Before the first INIT after switching on, nobody knows where the logs are.
        assertEquals(Collections.emptyList(), RunPage.names(null));
        refuses("This run is not kept any more.", () -> RunPage.read(null, "2026-12-23-10-28-11-RED-run"));
    }

    @Test
    public void saysThatAnotherFileIsNoLog() {
        String[] others = {"", "Dear robot,\nthis is no log.\n", "{\"seconds\": 3}", "volts,speed\n12,40\n", "seconds,x,y,heading,mode\n",
                "\u0000\u0001\u0002\n\u0003"};
        for (String other : others) refuses("This is not the log of a run.", () -> RunPage.look(other, null));
    }

    private interface Question {
        void ask() throws Server.Refused;
    }

    private static void refuses(String why, Question q) {
        try {
            q.ask();
            fail("it should have said: " + why);
        } catch (Server.Refused e) {
            assertTrue(e.getMessage(), e.getMessage().startsWith(why));
        }
    }
}
