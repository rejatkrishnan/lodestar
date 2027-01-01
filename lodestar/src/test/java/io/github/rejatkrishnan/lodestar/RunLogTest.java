package io.github.rejatkrishnan.lodestar;

import static io.github.rejatkrishnan.lodestar.command.Commands.run;
import static io.github.rejatkrishnan.lodestar.command.Commands.sequence;
import static io.github.rejatkrishnan.lodestar.command.Commands.waitUntil;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.dashboard.Dashboard;
import io.github.rejatkrishnan.lodestar.dashboard.LastRun;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.CrServoIO;
import io.github.rejatkrishnan.lodestar.hardware.Devices;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.hardware.ServoIO;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.Mechanism;
import io.github.rejatkrishnan.lodestar.mechanism.Positions;
import io.github.rejatkrishnan.lodestar.mechanism.Roller;
import io.github.rejatkrishnan.lodestar.mechanism.Sensor;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.sim.MemoryLogs;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.junit.Before;
import org.junit.Test;

public class RunLogTest {
    /** A mechanism that a team has written itself, and that shows no number on the dashboard. */
    private static final class Feeder extends Mechanism {
        ServoIO pusher, stop;
        CrServoIO wheel;

        Feeder() {
            super("feeder");
        }

        @Override
        protected void connect(Devices devices) {
            pusher = devices.servo("pusher");
            wheel = devices.crServo("feed, wheel");
            stop = devices.servo("stop");
        }
    }

    private static final class Robot extends LodestarRobot {
        final Flywheel wheel = add(new Flywheel("launcher"));
        final Positions gate = add(new Positions("gate").at("down", 0.6).at("up", 0.9));
        final Roller intake = add(new Roller("intake"));
        final Sensor beam = add(new Sensor("beam"));
        String trouble;

        Robot() {
            motors("fl", "fr", "bl", "br");
            pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            size(16, 15.125);
            add(new Mechanism("lights") {
                @Override
                protected void connect(Devices devices) {}

                @Override
                public String status() {
                    return "on";
                }

                @Override
                public String problem() {
                    return trouble;
                }
            });
            hideDashboard();
        }
    }

    private final SimHardware hardware = new SimHardware(new SimConfig(), 5);
    private final Robot robot = new Robot();
    private String[] titles;
    private final List<String[]> rows = new ArrayList<>();

    @Before
    public void press_init() {
        hardware.logs = new MemoryLogs(2);
        hardware.saveCalibration(TestRobot.tunedOnce().withOdometry("Pinpoint"));
        Dashboard.showOpMode("RED, far side");
        robot.connect(hardware);
        hardware.matchMechanisms(robot);
        robot.drive.setPose(Pose.of(0, 0, 90));
    }

    private void loops(int n) {
        for (int i = 0; i < n; i++) {
            robot.loop();
            hardware.advance(0.010);
        }
    }

    /** Ends the run and reads its log. */
    private void end() {
        robot.close();
        read();
    }

    private void read() {
        String name = hardware.logs.names().get(0);
        assertTrue(name, name.matches("\\d{4}(-\\d\\d){5}-RED-far-side-run"));
        String[] lines = hardware.logs.read(name).split("\n");
        titles = lines[0].split(",");
        for (int i = 1; i < lines.length; i++) {
            // Only the events are in quotes, because only they can have commas in them.
            int from = lines[i].indexOf('"'), to = lines[i].lastIndexOf('"');
            String events = from < 0 ? "" : lines[i].substring(from + 1, to);
            String[] row = (from < 0 ? lines[i] : lines[i].substring(0, from) + lines[i].substring(to + 1)).split(",", -1);
            assertEquals(lines[i], titles.length, row.length);
            row[column("event")] = events;
            rows.add(row);
        }
    }

    private int column(String title) {
        int i = Arrays.asList(titles).indexOf(title);
        assertTrue(title, i >= 0);
        return i;
    }

    private double number(int row, String title) {
        return Double.parseDouble(rows.get(row)[column(title)]);
    }

    /** All events, each with the time in front of it. */
    private List<String> events() {
        List<String> all = new ArrayList<>();
        for (String[] row : rows) {
            for (String each : row[column("event")].split(" \\| ")) if (!each.isEmpty()) all.add(each);
        }
        return all;
    }

    @Test
    public void showsWhatTheRobotAndItsMechanismsDid() {
        robot.started(false);
        robot.run(robot.wheel.spinUp(3000));
        robot.run(robot.gate.to("up"));
        robot.run(robot.intake.in());
        robot.run(robot.drive.follow(Path.from(0, 0, 90).lineTo(0, 20).build()));
        loops(100);
        hardware.loseOdometry(0.005);
        hardware.simSensor("beam").sees(true);
        loops(100);
        end();

        assertEquals(200, rows.size());
        assertEquals("launcher,launcher goal,launcher power,launcher ready,gate,intake power,beam,event,Lodestar " + Lodestar.VERSION
                + ",RED  far side,16.00 x 15.13 in,launcher: wheel; gate: servo; intake: roller; beam: sensor",
                String.join(",", Arrays.copyOfRange(titles, column("realHeading") + 1, titles.length)));
        assertEquals(20, number(199, "y"), 0.5);
        assertEquals(hardware.truePose().y, number(199, "realY"), 0.2);
        assertEquals(3000, number(199, "launcher"), 60);
        assertEquals(3000, number(199, "launcher goal"), 0);
        assertEquals(1, number(199, "launcher ready"), 0);
        assertEquals(0, number(20, "launcher ready"), 0);
        assertEquals(0.9, number(199, "gate"), 1e-9);
        assertEquals(1, number(199, "intake power"), 1e-9);
        assertEquals("nothing in front of it yet", 0, number(99, "beam"), 0);
        assertEquals("something is there", 1, number(101, "beam"), 0);
        assertEquals(0.7, number(30, "pathSeconds"), 0.4);
        assertEquals(1, number(199, "floorGrip"), 0.07);
        int failed = 0;
        for (int i = 0; i < rows.size(); i++) if (number(i, "odometryRead") == 0) failed++;
        assertEquals(1, failed);
    }

    /** If a servo does not move, somebody wants to know whether it was ever told to. */
    @Test
    public void saysWhatEachServoIsTold() {
        LodestarRobot its = new LodestarRobot() {
            {
                motors("fl", "fr", "bl", "br");
                pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
                add(new Positions("claw left", "claw right").at("open", 0.2, 0.8));
                hideDashboard();
            }
        };
        Feeder feeder = its.add(new Feeder());
        its.connect(hardware);
        its.started(false);
        for (int i = 0; i < 200; i++) {
            if (i == 50) feeder.pusher.setPosition(0.45);
            if (i == 80) feeder.wheel.setPower(-0.5);
            if (i == 120) feeder.pusher.setPosition(Double.NaN); // the servo stays where it is
            if (i == 150) feeder.pusher.setPosition(0.02);
            if (i == 180) feeder.pusher.letGo();
            its.loop();
            hardware.advance(0.010);
        }
        its.close();
        read();
        String all = String.join(",", titles);
        assertTrue(all, all.contains(",claw left,servo claw left,servo claw right,servo pusher,servo feed  wheel,servo stop,event,"));
        assertTrue(all, all.endsWith(",claw left: servo; servo claw left: servo; servo claw right: servo; servo pusher: servo;"
                + " servo feed  wheel: servo; servo stop: servo"));
        String[] pusher = {"", "0.450", "0.450", "0.020", ""}, wheel = {"", "", "-0.500", "-0.500", "-0.500"};
        int[] at = {49, 50, 149, 150, 180};
        for (int i = 0; i < at.length; i++) {
            assertEquals("pusher in row " + at[i], pusher[i], rows.get(at[i])[column("servo pusher")]);
            assertEquals("wheel in row " + at[i], wheel[i], rows.get(at[i])[column("servo feed  wheel")]);
            assertEquals("nobody has told it anything", "", rows.get(at[i])[column("servo stop")]);
        }
    }

    /** Also when it was pressed for only a moment, or still is when the program ends. */
    @Test
    public void saysWhichButtonsArePressed() {
        robot.started(false);
        loops(50);
        robot.pressed("gamepad1", "right bumper", true);
        loops(50);
        robot.pressed("gamepad1", "right bumper", false);
        robot.pressed("gamepad2", "A", true);
        loops(1);
        robot.pressed("gamepad2", "A", false);
        loops(50);
        robot.pressed("gamepad1", "X", true);
        loops(50);
        end();
        assertEquals("[position set, START, begin [gamepad1] right bumper, done [gamepad1] right bumper, begin [gamepad2] A, done [gamepad2] A,"
                + " begin [gamepad1] X]", events().toString());
        assertEquals("begin [gamepad1] right bumper", rows.get(50)[column("event")]);
    }

    /** The button of a broken gamepad must not push everything else out of the log. */
    @Test
    public void aBrokenButtonDoesNotFillTheLog() {
        robot.started(false);
        for (int i = 0; i < 3000; i++) {
            robot.pressed("gamepad1", "B", i % 2 == 0);
            loops(1);
        }
        robot.pressed("gamepad1", "B", true);
        loops(1);
        end();
        long begins = events().stream().filter(e -> e.equals("begin [gamepad1] B")).count(), ends = events().stream()
                .filter(e -> e.equals("done [gamepad1] B")).count();
        assertTrue("" + begins, begins > 100 && begins < 400);
        assertTrue(begins + " and " + ends, Math.abs(begins - ends) < 2);
        assertTrue(events().contains("START"));
    }

    /** The drivers see it for as long as it is wrong, and the log has it once. */
    @Test
    public void saysWhatIsWrongWithAMechanism() {
        robot.started(false);
        for (int i = 0; i < 3; i++) {
            loops(50);
            assertEquals("[]", robot.problems().toString());
            robot.trouble = "The lights are out.";
            loops(50);
            assertEquals("[The lights are out.]", robot.problems().toString());
            robot.trouble = null;
        }
        end();
        assertEquals(1, events().stream().filter(e -> e.contains("The lights are out.")).count());
    }

    /** Somebody has pressed INIT and later STOP. Nobody wants to look at that, unless something was wrong. */
    @Test
    public void isNotKeptIfTheProgramNeverStarted() {
        for (boolean trouble : new boolean[] {false, true}) {
            robot.trouble = trouble ? "The lights are out." : null;
            for (int i = 0; i < 300; i++) {
                robot.loopBeforeStart(true);
                hardware.advance(0.2);
            }
            robot.close();
            assertEquals(trouble ? 1 : 0, hardware.logs.names().size());
            if (!trouble) robot.connect(hardware);
        }
    }

    @Test
    public void tellsAboutEveryCommandAndWarning() {
        for (int i = 0; i < 300; i++) {
            robot.loopBeforeStart(true);
            hardware.advance(0.010);
        }
        robot.started(true);
        loops(40);
        robot.run(sequence(
                run(() -> {}),
                robot.drive.follow(Path.from(0, 0, 90).lineTo(0, 24).doAt(0.8, robot.intake.in()).build())
                        .with(robot.wheel.spinUp(1000)),
                waitUntil(() -> false).timeout(0.3),
                sequence(robot.gate.to("up").named("open | \"now\""), waitUntil(() -> false).until(() -> true)).named("score"),
                run(() -> robot.drive.setPose(Pose.of(5, 5, 90))),
                robot.intake.out().timeout(0.2),
                run(() -> {}).repeatedly()));
        loops(500);
        end();

        // Before START one row in 0.05 seconds is enough.
        assertEquals(300 / 5 + 540, rows.size(), 12);
        String drive = "[drive] follow Path (0.00, 0.00, 90.0 deg) to (0.00, 24.00, 90.0 deg), 24 in";
        assertEquals(String.join("\n",
                "position set",
                "READY",
                "START",
                "did [] run",
                "begin " + drive,
                "begin [launcher] launcher spin up",
                "done [launcher] launcher spin up",
                "begin [intake] intake in",
                "stopped [intake] intake in",
                "done " + drive,
                "begin [] wait until",
                "time up [] wait until",
                "begin [steps] score",
                "begin [gate] open / 'now'",
                "done [gate] open / 'now'",
                "stopped [] wait until",
                "done [steps] score",
                "did [] run",
                "position set",
                "begin [intake] intake out",
                "done [intake] intake out", // it would go on forever, so its time limit is its end
                "begin [] run",
                "stopped [] run"), String.join("\n", events()));
    }

    @Test
    public void aCommandOnEveryLoopDoesNotFillTheLog() {
        robot.started(false);
        for (int i = 0; i < 1000; i++) {
            robot.run(robot.intake.in()); // takes the place of itself
            robot.run(robot.wheel.spin(1000)); // done at once
            loops(1);
        }
        for (int i = 0; i < 1000; i++) {
            robot.run(robot.wheel.spin(1000 + i).named("speed " + i));
            loops(1);
        }
        end();
        List<String> events = events();
        assertEquals("[position set, START, begin [intake] intake in, did [launcher] launcher spin, did [launcher] speed 0]",
                events.subList(0, 5).toString());
        assertTrue("" + events.size(), events.size() < 400);
        int warnings = 0;
        for (String each : events) if (each.startsWith("warning: So many commands begin")) warnings++;
        assertEquals(1, warnings);
    }

    /** Or else the run page takes the end of the next drive for the end of this one, and says that something held the robot back. */
    @Test
    public void whatBeginsInTheLogAlsoEndsThere() {
        robot.started(false);
        for (int way = 0; way < 2; way++) {
            robot.run(robot.drive.follow(Path.from(0, 60 * way, 90).lineTo(0, 60 - 60 * way).keepHeading().build()).named("path"));
            for (int i = 0; i < 300; i++) {
                robot.run(run(() -> {}).named("number " + i));
                loops(1);
            }
            loops(300);
        }
        end();
        List<String> drives = new ArrayList<>();
        for (String each : events()) if (each.contains("[drive]")) drives.add(each);
        assertEquals("[begin [drive] path, done [drive] path, begin [drive] path, done [drive] path]", drives.toString());
        assertEquals("So many commands begin that they are not all in the log. Something starts one on every loop.", LastRun.trouble());
    }

    @Test
    public void aLongRunKeepsItsEndAndWhatWasStillGoingOn() {
        robot.started(false);
        robot.run(robot.intake.in());
        robot.run(robot.wheel.spinUp(3000));
        loops(16100);
        end();
        assertEquals(16000, rows.size());
        assertEquals(161, number(15999, "seconds"), 0.2);
        assertEquals("[begin [intake] intake in, stopped [intake] intake in]", events().toString());
    }

    @Test
    public void saysWhenARobotGaveUp() {
        hardware.sim.walls(20, 16, 15.125);
        robot.started(false);
        robot.run(robot.drive.follow(Path.from(0, 0, 90).lineTo(0, 40).build()));
        loops(600);
        end();
        assertTrue(events().toString(), events().get(3).startsWith("gave up [drive] follow Path"));
    }

    /** What the robot finds out at a wall tells how good its odometry was. */
    @Test
    public void saysHowFarOffTheRobotWasAtTheWall() {
        hardware.sim.walls(70.67, 16, 15.125);
        hardware.place(Pose.of(20, -56.2, 88));
        while (!robot.loopBeforeStart(true)) hardware.advance(0.010);
        robot.drive.setPose(Pose.of(20, -55, 90));
        robot.started(true);
        robot.run(robot.drive.squareUp());
        loops(600);
        end();
        String events = String.join(", ", events());
        assertTrue(events, events.contains("begin [drive] square up, was off [drive] "));
        String asMuch = "1\\.[0-4] in and (1\\.[89]|2\\.[012]) degrees";
        assertTrue(events, events.matches(".*was off \\[drive\\] " + asMuch + ", done \\[drive\\] square up"));
    }
}
