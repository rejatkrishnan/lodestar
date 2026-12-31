package io.github.rejatkrishnan.lodestar.dashboard;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.Logs;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.hardware.SensorIO;
import io.github.rejatkrishnan.lodestar.hardware.Storage;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.Positions;
import io.github.rejatkrishnan.lodestar.mechanism.Roller;
import io.github.rejatkrishnan.lodestar.mechanism.Sensor;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.sim.MemoryLogs;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.sim.SimRobot;
import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStreamReader;
import java.lang.reflect.Proxy;
import java.net.Socket;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Map;
import java.util.Properties;
import java.util.TreeMap;
import java.util.concurrent.atomic.AtomicBoolean;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** What the page is told, and what happens when somebody presses its buttons. */
public class DashboardTest {
    private final List<String> asked = new ArrayList<>();
    private String now, says, problem;

    private final Dashboard.DryRuns runs = new Dashboard.DryRuns() {
        @Override
        public void look() {
            asked.add("look");
        }

        @Override
        public Map<String, Boolean> programs() {
            Map<String, Boolean> all = new TreeMap<>();
            all.put("RED \"audience\"", true);
            all.put("Driver control", false);
            return all;
        }

        @Override
        public String now() {
            return now;
        }

        @Override
        public boolean isStarted() {
            return now != null;
        }

        @Override
        public String says() {
            return says;
        }

        @Override
        public List<String> troubles() {
            return Collections.singletonList("Look here");
        }

        @Override
        public String init(String program) {
            asked.add("init " + program);
            return problem;
        }

        @Override
        public String start() {
            asked.add("start");
            return problem;
        }

        @Override
        public String stop() {
            asked.add("stop");
            return problem;
        }

        @Override
        public void alive() {
            asked.add("alive");
        }
    };

    private static final class Robot extends LodestarRobot {
        final Roller intake = add(new Roller("intake"));
        final Positions claw = add(new Positions("claw").at("open", 0.2).at("closed", 0.6).startAt("open"));

        @Live(min = 0, max = 2)
        double feedTime = 0.8;

        Robot(boolean pages) {
            motors("fl", "fr", "bl", "br");
            pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            game(new Biobuzz());
            if (!pages) noDashboard();
        }
    }

    @Before
    public void ownPort() throws IOException {
        TestPort.take();
    }

    @After
    public void nobodyOffersAnything() {
        Dashboard.offer(null);
        TestPort.giveBack();
    }

    @Test
    public void thePageCanBeginDryRuns() {
        Dashboard.offer(runs);
        assertNull(Dashboard.receive("look", "", ""));
        assertNull(Dashboard.receive("init", "Driver control", ""));
        assertNull(Dashboard.receive("start", "", ""));
        assertNull(Dashboard.receive("alive", "", ""));
        problem = "Not now";
        assertEquals("Not now", Dashboard.receive("stop", "", ""));
        assertEquals("[look, init Driver control, start, alive, stop]", asked.toString());

        String programs = "{\"programs\":[{\"name\":\"Driver control\",\"auto\":false},{\"name\":\"RED \\\"audience\\\"\",\"auto\":true}],";
        assertEquals(programs + "\"now\":\"\",\"started\":false,\"says\":\"\",\"troubles\":[\"Look here\"]}", Dashboard.describe(runs));
        now = "Driver control";
        says = "It is over";
        assertEquals(programs + "\"now\":\"Driver control\",\"started\":true,\"says\":\"It is over\",\"troubles\":[\"Look here\"]}",
                Dashboard.describe(runs));
    }

    /** An older app has no lock for motors, and in a project without Lodestar's own programs nobody offers dry runs before the first INIT. */
    @Test
    public void withoutDryRunsThePageStillLooks() {
        assertNull(Dashboard.receive("look", "", ""));
        assertNull(Dashboard.receive("alive", "", ""));
        assertEquals("No OpMode is running.", Dashboard.receive("init", "Driver control", ""));
    }

    /** Somebody opens the page of a robot that has just been switched on. */
    @Test
    public void knowsTheRobotBeforeAnyProgramHasRun() throws Server.Refused {
        Robot its = new Robot(true);
        RobotCalibration tuning = TestRobot.tunedOnce().withHardestPush(170);
        MemoryLogs logs = new MemoryLogs(2);
        logs.save("run", "Yesterday", out -> out.append("seconds\n"));
        Dashboard.open(its, new Storage() {
            @Override
            public RobotCalibration loadCalibration() {
                return tuning;
            }

            @Override
            public void saveCalibration(RobotCalibration calibration) {}

            @Override
            public Logs logs() {
                return logs;
            }
        });
        Object info = ReadJson.read(Dashboard.describe());
        assertEquals(its.length(), PathMakerTest.<Double>get(info, "robot", "length"), 0);
        assertEquals("BIOBUZZ 2026-27", PathMakerTest.get(info, "game"));
        assertEquals(true, PathMakerTest.get(info, "robot", "tuned"));
        assertTrue(PathMakerTest.<List<Object>>get(info, "tags").size() > 3);
        assertEquals("nothing that anybody could change", "[]", PathMakerTest.get(info, "values").toString());

        Object paths = ReadJson.read(Dashboard.paths("look", Collections.singletonMap("code", "Path p = Path.from(0, -50, 0).lineTo(40, -50).build();")));
        assertEquals("your robot", PathMakerTest.get(paths, "robot", "whose"));
        assertEquals(170, its.tuning().hardestPush(), 1e-9);
        assertEquals("No OpMode is running.", Dashboard.receive("run", "Intake.in", ""));
    }

    private static final class Sensing extends LodestarRobot {
        final Sensor beam = add(new Sensor("beam").countsBalls()), color = add(new Sensor("color").near(1.5)), far = add(new Sensor("far").near(20));

        Sensing() {
            motors("fl", "fr", "bl", "br");
            pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            game(new Biobuzz());
        }
    }

    private static void goOn(LodestarRobot robot, SimHardware world) {
        for (int i = 0; i < 20; i++) {
            robot.loop();
            world.advance(0.010);
        }
    }

    /** In the simulator, nobody can hold a hand in front of a sensor. So there are two buttons for that. */
    @Test
    public void aButtonCoversASimulatedSensor() {
        SimHardware world = SimHardware.like(TestRobot.tunedOnce(), 1);
        for (String each : new String[] {"color", "far"}) {
            world.sensor(each);
            world.simSensor(each).takesTime = true;
        }
        Sensing robot = new Sensing();
        robot.connect(world);
        robot.started(false);
        goOn(robot, world);
        assertFalse(robot.beam.sees());
        for (String each : new String[] {"beam", "color"}) assertNull(Dashboard.receive("run", each + ".Cover", ""));
        goOn(robot, world);
        assertTrue(robot.beam.sees() && robot.color.sees() && !robot.far.sees());
        assertNull(Dashboard.receive("run", "beam.Uncover", ""));
        goOn(robot, world);
        assertFalse(robot.beam.sees());
        assertEquals("something has passed the one that counts them", 1, robot.ballsInside().size());

        // How near something has to be, for those that measure it
        assertTrue(Dashboard.describe().contains("Cover"));
        Object info = ReadJson.read(Dashboard.describe());
        List<Object> values = PathMakerTest.get(info, "values");
        List<String> near = new ArrayList<>();
        for (Object each : values) {
            if (PathMakerTest.get(each, "name").equals("Near")) near.add(PathMakerTest.get(each, "group") + " " + PathMakerTest.get(each, "high"));
        }
        assertEquals("[color 12.0, far 40.0]", near.toString());
        world.simSensor("color").covered = false;
        world.simSensor("color").inches = 3;
        assertNull(Dashboard.receive("set", "color.Near", "3.5"));
        goOn(robot, world);
        assertTrue("3 in is near enough now", robot.color.sees());
        robot.close();
    }

    /** On a real robot, a hand does that, and there is nothing to cover on the page. */
    @Test
    public void aRealSensorHasNoSuchButton() {
        SimHardware world = SimHardware.like(TestRobot.tunedOnce(), 1);
        SensorIO real = () -> Double.POSITIVE_INFINITY;
        RobotHardware hub = (RobotHardware) Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[] {RobotHardware.class},
                (self, method, args) -> method.getName().equals("sensor") ? real : method.invoke(world, args));
        Sensing robot = new Sensing();
        robot.connect(hub);
        robot.started(false);
        goOn(robot, world);
        assertFalse(Dashboard.describe(), Dashboard.describe().contains("Cover"));
        robot.close();
    }

    // ---- Numbers that somebody has saved --------------------------------------------------------------------

    /** Runs a robot in the background, as a program does. */
    private static Thread drives(Robot robot, SimHardware world, AtomicBoolean stop) {
        Thread program = new Thread(() -> {
            while (!stop.get()) {
                robot.loop();
                world.advance(0.010);
                Thread.yield();
            }
        });
        program.start();
        return program;
    }

    /** The numbers in the file, without what the code said about them at that time. */
    private static Map<String, String> saved(Storage hub) {
        Map<String, String> numbers = new TreeMap<>();
        Properties all = hub.loadValues();
        for (String key : all.stringPropertyNames()) if (!key.endsWith(" in the code")) numbers.put(key, all.getProperty(key));
        return numbers;
    }

    @Test
    public void savesWhatPeopleHaveChanged() throws InterruptedException {
        SimHardware hub = SimHardware.like(TestRobot.tunedOnce(), 1);
        Robot robot = new Robot(true);
        robot.connect(hub);
        assertNull(Dashboard.receive("set", "My values.feedTime", "1.5"));
        assertEquals("nobody has looked at it yet", "Not saved, because the program is busy with something else. Try again.",
                Dashboard.receive("save", "", ""));
        assertNull(hub.loadValues());

        AtomicBoolean stop = new AtomicBoolean();
        Thread program = drives(robot, hub, stop);
        assertNull(Dashboard.receive("set", "My values.feedTime", "1.25"));
        assertNull(Dashboard.receive("save", "", ""));
        assertEquals("{My values.feedTime=1.25}", saved(hub).toString());
        assertEquals("Press START first.", Dashboard.receive("run", "intake.in", ""));
        stop.set(true);
        program.join();

        // Most people think of it after STOP. By then, some other program may use the servo.
        assertNull(Dashboard.receive("set", "claw.open", "0.3"));
        robot.loop();
        assertEquals("it follows", 0.3, hub.simServo("claw").signal(), 0);
        assertNull(Dashboard.receive("set", "My values.feedTime", "0.5"));
        robot.close();
        assertNull(Dashboard.receive("set", "claw.open", "0.4"));
        assertNull(Dashboard.receive("set", "Driving.Grip", "0.7"));
        assertNull(Dashboard.receive("save", "", ""));
        assertEquals("nothing moves any more", 0.3, hub.simServo("claw").signal(), 0);
        assertEquals("{Driving.Grip=0.7, My values.feedTime=0.5, claw.open=0.4}", saved(hub).toString());
        assertTrue("the page shows it", Dashboard.describe().contains("\"name\":\"feedTime\",\"note\":\"\",\"low\":0,\"high\":2,\"now\":0.5"));
        assertEquals("No OpMode is running.", Dashboard.receive("run", "intake.in", ""));
        assertEquals("No OpMode is running.", Dashboard.receive("move", "intake.Power", "1"));

        // The next program has them
        Robot next = new Robot(true);
        next.connect(hub);
        assertEquals(0.5, next.feedTime, 0);
        assertEquals(0.7, next.tuning().grip, 0);
        assertEquals("the servo begins there", 0.4, hub.simServo("claw").signal(), 0);
        assertEquals(3, Dashboard.changedValues());
        next.close();
        assertNull(Dashboard.receive("reset", "", ""));
        assertNull(Dashboard.receive("save", "", ""));
        assertEquals("{}", hub.loadValues().toString());
    }

    /** Each of them has its own numbers, for example an autonomous and the driver control program. */
    @Test
    public void onlySavesTheNumbersOfItsOwnProgram() {
        SimHardware hub = SimHardware.like(TestRobot.tunedOnce(), 1);
        Object auto = new Object() {
            @Live(max = 10)
            double leaveAt = 7;
        };
        for (Object program : new Object[] {auto, null}) {
            Robot robot = new Robot(true);
            if (program != null) robot.showLive(program);
            robot.connect(hub);
            assertNull(Dashboard.receive("set", program == null ? "My values.feedTime" : "My values.leaveAt", "1.5"));
            robot.close();
            assertNull(Dashboard.receive("save", "", ""));
        }
        assertEquals("1.5", hub.loadValues().getProperty("My values.feedTime"));
        assertEquals("1.5", hub.loadValues().getProperty("My values.leaveAt"));
        assertNull(Dashboard.receive("reset", "", ""));
        assertNull(Dashboard.receive("save", "", ""));
        assertEquals("{My values.leaveAt=1.5}", saved(hub).toString());
    }

    /** Whoever changes a number in the code later means that one. Otherwise nobody would understand why the robot does not do it. */
    @Test
    public void theCodeCountsAgainOnceSomebodyChangesIt() {
        SimHardware hub = SimHardware.like(TestRobot.tunedOnce(), 1);
        Robot robot = new Robot(true);
        double inCode = robot.feedTime;
        robot.connect(hub);
        assertNull(Dashboard.receive("set", "My values.feedTime", "1.5"));
        assertNull(Dashboard.receive("set", "Driving.Grip", "0.7"));
        robot.close();
        assertNull(Dashboard.receive("save", "", ""));

        Robot changed = new Robot(true);
        changed.feedTime = inCode + 0.1;
        changed.connect(hub);
        assertEquals(inCode + 0.1, changed.feedTime, 0);
        assertEquals("nobody has touched this one", 0.7, changed.tuning().grip, 0);
        changed.close();

        Robot same = new Robot(true);
        same.connect(hub);
        assertEquals(1.5, same.feedTime, 0);
        same.close();
        Properties old = hub.loadValues();
        old.remove("My values.feedTime in the code"); // versions before 0.29.0 did not write that down
        hub.saveValues(old);
        changed = new Robot(true);
        changed.feedTime = inCode + 0.1;
        changed.connect(hub);
        assertEquals(1.5, changed.feedTime, 0);
        changed.close();
    }

    /** One with a launcher, and nobody has written down how fast it has to turn. */
    private static final class Launching extends LodestarRobot {
        @Live(max = 2)
        double feedTime = 0.8;

        final Flywheel launcher = add(new Flywheel("launcher"));

        Launching() {
            motors("a", "b", "c", "d");
            pinpoint("p", OdometryPod.GOBILDA_4_BAR);
        }
    }

    /** With a gamepad, and without anybody at a laptop. Nothing else is saved with that. */
    @Test
    public void aDriverSavesTheNumbersOfOneMechanism() throws InterruptedException {
        SimHardware hub = SimHardware.like(TestRobot.tunedOnce(), 1);
        Launching robot = new Launching();
        robot.connect(hub);
        assertNull(Dashboard.receive("set", "My values.feedTime", "1.5"));
        robot.loop();
        for (int i = 0; i < 5; i++) {
            robot.launcher.correct(50);
            robot.saveNumbers(robot.launcher);
        }
        assertEquals("the page shows it", true, Dashboard.describe().contains("\"now\":3250,\"code\":3000"));
        robot.close();
        for (int i = 0; i < 300 && (hub.loadValues() == null || !saved(hub).toString().contains("3250")); i++) Thread.sleep(10);
        assertEquals("{launcher.RPM=3250.0}", saved(hub).toString());

        Launching next = new Launching();
        next.connect(hub);
        assertEquals(3250, next.launcher.rpmFor(30), 0);
        assertFalse(next.launcher.isGuessing());
        assertNull(Dashboard.receive("reset", "launcher.RPM", ""));
        next.loop();
        assertTrue("back to the guess", next.launcher.isGuessing());
        next.close();
    }

    @Test
    public void saysWhyADriversNumbersWereNotSaved() throws InterruptedException {
        SimHardware hub = SimHardware.like(TestRobot.tunedOnce(), 1);
        hub.standsInFor = new Storage() {
            @Override
            public RobotCalibration loadCalibration() {
                return null;
            }

            @Override
            public void saveCalibration(RobotCalibration calibration) {}

            @Override
            public void saveValues(Properties values) {
                throw new IllegalStateException("The hub is full.");
            }
        };
        Launching robot = new Launching();
        robot.connect(hub);
        robot.saveNumbers(robot.launcher);
        for (int i = 0; i < 300 && !robot.problems().contains("Not saved: The hub is full."); i++) {
            Thread.sleep(10);
            robot.loop();
            hub.advance(0.010);
        }
        assertTrue(robot.problems().toString(), robot.problems().contains("Not saved: The hub is full."));
        robot.close();
    }

    @Test
    public void saysWhyNothingWasSaved() {
        SimHardware hub = SimHardware.like(TestRobot.tunedOnce(), 1);
        hub.standsInFor = new Storage() {
            @Override
            public RobotCalibration loadCalibration() {
                return null;
            }

            @Override
            public void saveCalibration(RobotCalibration calibration) {}

            @Override
            public void saveValues(Properties values) {
                throw new IllegalStateException("The hub is full.");
            }
        };
        Robot robot = new Robot(true);
        robot.connect(hub);
        robot.close();
        assertEquals("The hub is full.", Dashboard.receive("save", "", ""));
    }

    /** At a competition the pages are closed. The robot has to drive exactly as it did in practice. */
    @Test
    public void savedNumbersCountWithoutThePages() throws IOException {
        SimHardware hub = SimHardware.like(TestRobot.tunedOnce(), 1);
        Properties saved = new Properties();
        saved.setProperty("My values.feedTime", "1.25");
        saved.setProperty("Driving.Grip", "0.7");
        hub.saveValues(saved);
        AtomicBoolean pages = new AtomicBoolean(true);
        hub.standsInFor = new Storage() {
            @Override
            public RobotCalibration loadCalibration() {
                return null;
            }

            @Override
            public void saveCalibration(RobotCalibration calibration) {}

            @Override
            public Properties loadValues() {
                return saved;
            }

            @Override
            public boolean hasPages() {
                return pages.get();
            }
        };
        for (boolean inCode : new boolean[] {true, false}) {
            for (boolean onTheHub : new boolean[] {true, false}) {
                pages.set(onTheHub);
                Robot robot = new Robot(inCode);
                robot.connect(TestRobot.notSimulated(hub));
                assertEquals(1.25, robot.feedTime, 0);
                assertEquals(0.7, robot.tuning().grip, 0);
                assertEquals(2, Dashboard.changedValues());
                assertEquals(inCode && onTheHub, TestPort.isOpen());
                robot.loop();
                robot.close();
            }
        }
        // The rules say nothing against the simulator on a laptop
        Robot robot = new Robot(false);
        robot.connect(SimHardware.like(TestRobot.tunedOnce(), 1));
        assertTrue(TestPort.isOpen());
        robot.close();
    }

    // ---- The picture of the field --------------------------------------------------------------------------------

    /** What the team has named is on the page, and so is what the robot has run into. */
    @Test
    @SuppressWarnings("unchecked")
    public void showsWhatTheRobotStaysAwayFrom() throws IOException {
        SimHardware hardware = SimHardware.like(TestRobot.tunedOnce(), 1);
        hardware.place(Pose.of(-44, -12.75, 0));
        hardware.sim.post(4, -40, 9);
        TestRobot robot = new TestRobot(false, false) {{ size(18, 18, 30); }}; // too tall for the way through under the HIVE
        robot.connect(hardware);
        while (!robot.loopBeforeStart(true)) hardware.advance(0.010);
        robot.drive.setPose(hardware.truePose());
        robot.started(false);
        Dashboard.attach(robot);
        try (Socket page = TestPort.listen()) {
            BufferedReader in = new BufferedReader(new InputStreamReader(page.getInputStream()));
            hears(in, "plans");
            assertNull(state(robot, hardware, in).get("avoids"));
            robot.drive.avoid(Obstacle.box("balls", -50, 30, -30, 45));
            robot.run(robot.drive.findWayTo(44, -12.75, 180));
            List<Map<String, Object>> shown = (List<Map<String, Object>>) state(robot, hardware, in).get("avoids");
            assertEquals("[{kind=shape, color=gray, text=, at=[-50.0, 30.0, -30.0, 30.0, -30.0, 45.0, -50.0, 45.0]},"
                            + " {kind=text, color=ink, text=balls, at=[-40.0, 37.5]}]",
                    shown.toString());
            for (int i = 0; i < 300 && robot.drive.avoided().size() == 1; i++) {
                robot.loop();
                hardware.advance(0.010);
            }
            shown = (List<Map<String, Object>>) state(robot, hardware, in).get("avoids");
            assertEquals(4, shown.size());
            assertEquals("circle", shown.get(2).get("kind"));
            assertEquals("something in the way", shown.get(3).get("text"));
        }
        robot.close();
    }

    /** A team can only find out on this page whether its camera really sees the others. */
    @Test
    @SuppressWarnings("unchecked")
    public void showsOtherRobots() throws Exception {
        SimHardware hardware = SimHardware.like(TestRobot.tunedOnce(), 1);
        hardware.place(Pose.of(-40, -45, 0));
        TestRobot robot = new TestRobot(false, false) {{ webcam("floor", CameraMount.at(7, 0, 9).pitchUp(-10)); }};
        robot.connect(hardware);
        while (!robot.loopBeforeStart(true)) hardware.advance(0.010);
        robot.drive.setPose(hardware.truePose());
        robot.started(false);
        Dashboard.attach(robot);
        try (Socket page = TestPort.listen()) {
            BufferedReader in = new BufferedReader(new InputStreamReader(page.getInputStream()));
            hears(in, "plans");
            Map<String, Object> alone = state(robot, hardware, in);
            assertNull(alone.get("others"));
            assertNull(alone.get("crowd"));
            hardware.others.add(SimRobot.parked(5, -45));
            for (int i = 0; i < 100; i++) {
                robot.loop();
                hardware.advance(0.010);
            }
            Map<String, Object> now = state(robot, hardware, in);
            List<List<Double>> there = (List<List<Double>>) now.get("crowd"), seen = (List<List<Double>>) now.get("others");
            assertEquals(1, there.size());
            assertEquals(5, there.get(0).get(0), 1e-9);
            assertEquals("robots that the camera sees", 1, seen.size());
            assertEquals("where it sees that one", 0, Math.hypot(seen.get(0).get(0) - 5, seen.get(0).get(1) + 45), 4);
            assertEquals("and that it stands", 0, Math.hypot(seen.get(0).get(2), seen.get(0).get(3)), 1e-9);
        }
        robot.close();
    }

    /** The balls that its camera has found, and in the simulator also those that are really there. */
    @Test
    @SuppressWarnings("unchecked")
    public void showsBalls() throws Exception {
        SimHardware hardware = SimHardware.like(TestRobot.tunedOnce(), 1);
        hardware.place(Pose.of(-40, -45, 0));
        TestRobot robot = new TestRobot(false, false) {{
            game(new Biobuzz());
            webcam("floor", CameraMount.at(7, 0, 9).pitchUp(-10));
        }};
        robot.connect(hardware);
        while (!robot.loopBeforeStart(true)) hardware.advance(0.010);
        robot.drive.setPose(hardware.truePose());
        robot.started(false);
        Dashboard.attach(robot);
        try (Socket page = TestPort.listen()) {
            BufferedReader in = new BufferedReader(new InputStreamReader(page.getInputStream()));
            hears(in, "plans");
            Map<String, Object> before = state(robot, hardware, in);
            assertNull(before.get("loose"));
            assertNull(before.get("balls"));
            hardware.loose.add(Biobuzz.POLLEN, -5, -45);
            hardware.loose.add(Biobuzz.BLUE_NECTAR, 0, -52);
            hardware.loose.add(Biobuzz.POLLEN, -60, -45); // behind it
            assertNull("nobody looks for balls yet", state(robot, hardware, in).get("balls"));
            robot.seenBalls();
            for (int i = 0; i < 100; i++) {
                robot.loop();
                hardware.advance(0.010);
            }
            Map<String, Object> now = state(robot, hardware, in);
            List<List<Double>> there = (List<List<Double>>) now.get("loose"), seen = (List<List<Double>>) now.get("balls");
            assertEquals(3, there.size());
            assertEquals("those that the camera sees", 2, seen.size());
            for (int i = 0; i < 2; i++) {
                List<Double> ball = there.get(i), its = seen.get(0).get(3).equals(ball.get(3)) ? seen.get(0) : seen.get(1);
                assertEquals("its place", 0, Math.hypot(its.get(0) - ball.get(0), its.get(1) - ball.get(1)), 2);
                assertEquals("its thickness", ball.get(2), its.get(2), 0);
                assertEquals("its color", ball.get(3), its.get(3), 0);
            }
            assertEquals(Biobuzz.POLLEN.color, there.get(0).get(3), 0);
            assertEquals(Biobuzz.BLUE_NECTAR.thick, there.get(1).get(2), 0);
        }
        robot.close();
    }

    /** What the page hears about the robot after one more loop. */
    @SuppressWarnings("unchecked")
    private static Map<String, Object> state(TestRobot robot, SimHardware hardware, BufferedReader page) throws IOException {
        hardware.advance(0.2);
        robot.loop();
        Dashboard.afterLoop(robot);
        hears(page, "state");
        return (Map<String, Object>) ReadJson.read(page.readLine().substring("data: ".length()));
    }

    // ---- Switched off and on ----------------------------------------------------------------------------------

    /** What the page hears, until it hears this. */
    private static String hears(BufferedReader page, String event) throws IOException {
        StringBuilder all = new StringBuilder();
        for (String line = page.readLine(); line != null; line = page.readLine()) {
            if (line.startsWith("event: ")) all.append(line.substring(7)).append(' ');
            if (line.equals("event: " + event)) return all.toString();
        }
        return all + "and then nothing any more";
    }

    @Test
    public void thePageHearsThatSomebodyHasSwitchedItOff() throws IOException {
        Robot its = new Robot(true);
        Storage hub = SimHardware.like(TestRobot.tunedOnce(), 1);
        Dashboard.open(its, hub);
        try (Socket page = TestPort.listen()) {
            BufferedReader in = new BufferedReader(new InputStreamReader(page.getInputStream()));
            String first = hears(in, "ended");
            assertTrue(first, first.startsWith("info "));
            assertFalse(first, first.contains("off"));
            long began = System.nanoTime();
            Dashboard.close();
            String then = hears(in, "off");
            assertTrue(then, then.endsWith("off "));
            assertTrue("and then nothing any more", hears(in, "never").endsWith("nothing any more"));
            assertTrue("at once", System.nanoTime() - began < 1500000000L);
        }
        assertFalse(TestPort.isOpen());
        Dashboard.open(its, hub);
        try (Socket page = TestPort.listen()) {
            String first = hears(new BufferedReader(new InputStreamReader(page.getInputStream())), "ended");
            assertFalse("it is on again", first.contains("off"));
        }
    }

    @Test
    public void thePageHearsThatAlsoWhileMuchElseIsNew() throws Exception {
        Robot its = new Robot(true);
        Storage hub = SimHardware.like(TestRobot.tunedOnce(), 1);
        Dashboard.offer(runs);
        AtomicBoolean isOver = new AtomicBoolean();
        Thread busy = new Thread(() -> {
            while (!isOver.get()) Dashboard.showDryRuns();
        });
        busy.start();
        try {
            for (int i = 0; i < 30; i++) {
                Dashboard.open(its, hub);
                try (Socket page = TestPort.listen()) {
                    BufferedReader in = new BufferedReader(new InputStreamReader(page.getInputStream()));
                    hears(in, "ended");
                    Dashboard.close();
                    String then = hears(in, "off");
                    assertTrue(i + ": " + then.length(), then.endsWith("off "));
                    assertTrue("and then not much any more", hears(in, "never").endsWith("nothing any more"));
                }
            }
        } finally {
            isOver.set(true);
            busy.join();
        }
    }
}
