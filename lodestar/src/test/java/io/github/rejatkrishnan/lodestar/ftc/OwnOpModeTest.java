package io.github.rejatkrishnan.lodestar.ftc;

import static io.github.rejatkrishnan.lodestar.command.Commands.defer;
import static io.github.rejatkrishnan.lodestar.command.Commands.either;
import static io.github.rejatkrishnan.lodestar.command.Commands.sequence;
import static io.github.rejatkrishnan.lodestar.command.Commands.waitSeconds;
import static io.github.rejatkrishnan.lodestar.command.Commands.waitUntil;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import io.github.rejatkrishnan.lodestar.Drive;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Commands;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.hardware.Devices;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.Mechanism;
import io.github.rejatkrishnan.lodestar.mechanism.PositionMotor;
import io.github.rejatkrishnan.lodestar.mechanism.Sensor;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.sim.MemoryLogs;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.HashSet;
import java.util.Iterator;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.function.BooleanSupplier;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** Teams use the robot in OpModes that they have written in their own way. */
public class OwnOpModeTest {
    private static final double LOOP = 0.010;
    private static final Pose START = Pose.of(-60, -20, 0);
    private static final Path OUT = Path.from(START).lineTo(-10, -20).curveTo(10, -20, 10, 0).lineTo(10, 20).turnTo(90).build();
    private static final Path BACK = Path.from(OUT.end()).lineTo(10, 0).curveTo(10, -20, -10, -20).lineTo(-50, -20).turnTo(0).build();

    private SimHardware hardware;
    private boolean posesAsReal;
    private Field field;
    private double fastest; // before START

    /** What the robot has besides its wheels. */
    private static final class Robot extends LodestarRobot {
        final PositionMotor lift = add(PositionMotor.lift("lift").ticksPerUnit(100).limits(0, 30));
        final Flywheel launcher = add(new Flywheel("launcher").ticksPerTurn(28).maxRpm(6000));
        final Sensor bottom = add(new Sensor("bottom"));

        Robot() {
            motors("fl", "fr", "bl", "br");
            pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            hideDashboard();
        }

        Robot(CameraMount camera) {
            this();
            webcam("Webcam 1", camera);
        }

        void adds(Mechanism another) {
            add(another);
        }
    }

    /** What FIRST's app does with an OpMode. */
    private final class Field implements OwnOpMode.World {
        private final OwnOpMode it;
        LodestarRobot robot;
        boolean started, over;
        double startsAt = Double.MAX_VALUE, endsAt = Double.MAX_VALUE;

        Field(OwnOpMode it) {
            this.it = it;
        }

        @Override
        public RobotHardware hardware() {
            return posesAsReal ? TestRobot.notSimulated(hardware) : hardware;
        }

        @Override
        public void begin(LodestarRobot its) {
            robot = its;
        }

        @Override
        public void beforeStart() {}

        @Override
        public boolean isStarted() {
            return started |= hardware.sim.seconds() >= startsAt;
        }

        @Override
        public boolean isOver() {
            return over |= hardware.sim.seconds() >= endsAt;
        }

        @Override
        public void next() {
            pass(LOOP);
        }
    }

    /** Lets time pass, whatever the program does meanwhile. */
    private void pass(double seconds) {
        double until = hardware.sim.seconds() + seconds;
        while (hardware.sim.seconds() < until - 1e-9) {
            hardware.advance(Math.min(LOOP, until - hardware.sim.seconds()));
            if (field.robot != null) field.robot.goOnAlone(!field.isOver());
            if (!field.isStarted()) fastest = Math.max(fastest, speed());
        }
    }

    private double speed() {
        Twist v = hardware.sim.trueVelocity();
        return Math.hypot(v.vx, v.vy);
    }

    private void isOnField(OpMode opMode, long day) {
        hardware = new SimHardware(new SimConfig(), day);
        hardware.saveCalibration(TestRobot.tunedOnce());
        hardware.place(START);
        begins(opMode);
    }

    private void begins(OpMode opMode) {
        OwnOpMode.elsewhere = (it, robot, which) -> field = new Field(it);
        opMode.telemetry = new Screen().over(null);
        opMode.gamepad1 = new Gamepad();
    }

    /** Runs an OpMode with init() and loop(): so many seconds of INIT, and then until something is true, but not longer than that. */
    private void run(OpMode opMode, double before, BooleanSupplier until, double atMost) {
        opMode.init();
        for (double t = 0; t < before; t += LOOP) opMode.init_loop();
        field.started = true;
        opMode.start();
        for (double end = hardware.sim.seconds() + atMost; hardware.sim.seconds() < end && !until.getAsBoolean(); ) opMode.loop();
        opMode.stop();
        field.it.end();
    }

    @Before
    public void nobodyRemembersAnything() {
        TestRobot.restartApp();
    }

    @After
    public void everythingIsAsBefore() {
        OwnOpMode.elsewhere = null;
    }

    /** A state machine, as most teams write one. */
    private static class Machine extends OpMode {
        final Robot robot = new Robot();
        int state;
        Runnable ownCode = () -> {};

        @Override
        public void init() {
            robot.init(this, START);
            robot.run(robot.drive.follow(OUT)); // it is too early for that, so it has to wait
        }

        @Override
        public void init_loop() {
            robot.update();
            telemetry.addLine(robot.status());
        }

        @Override
        public void loop() {
            robot.update();
            ownCode.run();
            if (state == 0 && !robot.drive.isBusy()) {
                robot.run(robot.drive.follow(BACK));
                state = 1;
            } else if (state == 1 && !robot.drive.isBusy()) {
                state = 2;
            }
        }
    }

    @Test
    public void stateMachineDrivesItsPaths() {
        for (long day = 1; day <= 5; day++) {
            Machine auto = new Machine();
            isOnField(auto, day);
            fastest = 0;
            run(auto, 2, () -> auto.state == 2, 15);
            assertEquals("day " + day, 2, auto.state);
            assertEquals("day " + day, 0, hardware.truePose().distanceTo(BACK.end()), 0.5);
            assertTrue("before START on day " + day + ": " + fastest + " in/s", fastest < 0.5);
            assertTrue(auto.robot.problems().toString(), auto.robot.problems().isEmpty());
        }
    }

    @Test
    public void startsBeforeItIsReady() {
        Machine auto = new Machine();
        isOnField(auto, 1);
        run(auto, 0.05, () -> auto.state == 2, 15);
        assertEquals(2, auto.state);
        assertEquals(0, hardware.truePose().distanceTo(BACK.end()), 0.5);
    }

    /** Some teams don't call update() before START, and some wait for something in init(). */
    @Test
    public void nobodyCallsUpdateBeforeStart() {
        Machine auto = new Machine() {
            @Override
            public void init() {
                super.init();
                pass(1.5);
            }

            @Override
            public void init_loop() {
                pass(LOOP);
            }

            @Override
            public void start() {
                pass(LOOP);
            }
        };
        isOnField(auto, 2);
        run(auto, 4, () -> auto.state == 2, 15);
        assertEquals(2, auto.state);
        assertEquals(0, hardware.truePose().distanceTo(BACK.end()), 0.5);
        assertTrue(fastest + " in/s before START", fastest < 0.5);
        assertTrue(auto.robot.problems().toString(), auto.robot.problems().isEmpty());
    }

    // ---- Linear OpModes --------------------------------------------------------------------------------------

    /** One line after another, with everything that a team may do in between. */
    private final class Linear extends LinearOpMode {
        final Robot robot;
        double sleeps, waits;
        boolean done;
        Runnable afterInit = () -> {};

        Linear() {
            this(new Robot());
        }

        Linear(Robot robot) {
            this.robot = robot;
        }

        @Override
        public void runOpMode() {
            robot.init(this, START);
            afterInit.run();
            robot.waitForStart();
            robot.run(robot.launcher.spin(3000));
            robot.runAndWait(robot.drive.follow(OUT));
            pass(sleeps);
            robot.waitSeconds(waits);
            robot.runAndWait(robot.drive.follow(BACK).with(robot.lift.to(20)));
            done = true;
        }
    }

    private void runLinear(Linear auto, double before, double seconds) {
        OwnOpMode.elsewhere = (it, robot, which) -> {
            field = new Field(it);
            field.startsAt = hardware.sim.seconds() + before;
            field.endsAt = field.startsAt + seconds;
            return field;
        };
        auto.runOpMode();
        field.it.end();
    }

    @Test
    public void linearOpModeDrivesOneLineAfterAnother() {
        for (double sleeps : new double[] {0, 1}) {
            Linear auto = new Linear();
            isOnField(auto, 3);
            auto.sleeps = sleeps;
            auto.waits = 0.5;
            fastest = 0;
            runLinear(auto, 1.5, 20);
            assertTrue(auto.done);
            assertEquals(0, hardware.truePose().distanceTo(BACK.end()), 0.5);
            assertEquals(20, auto.robot.lift.position(), 1);
            assertTrue(fastest + " in/s before START", fastest < 0.5);
            // It slept while the robot only held its place. That is fine.
            assertTrue(auto.robot.problems().toString(), auto.robot.problems().isEmpty());
        }
    }

    /** Nobody has plugged in the webcam. While people wait for START, there is time to look at its cable. */
    @Test
    public void showsBeforeStartThatACameraSendsNoPictures() {
        for (boolean works : new boolean[] {true, false}) {
            Linear auto = new Linear(new Robot(CameraMount.at(7, 0, 9).pitchUp(35)));
            isOnField(auto, 3);
            Screen screen = new Screen();
            auto.telemetry = screen.over(null);
            auto.afterInit = () -> hardware.cameras().get(0).sends = works;
            runLinear(auto, 8, 15);
            assertTrue(auto.done);
            String says = screen.lines().toString();
            assertTrue(says, says.contains("READY. Press START."));
            assertEquals(says, !works, says.contains("\"Webcam 1\" sends no pictures. Check its cable"));
            assertEquals("it drives without it", 0, hardware.truePose().distanceTo(BACK.end()), 1);
        }
    }

    /** After STOP, each line comes back at once. */
    @Test
    public void linearOpModeEndsWithStop() {
        Linear auto = new Linear();
        isOnField(auto, 3);
        runLinear(auto, 1.5, 1);
        assertTrue(auto.done);
        assertEquals(2.5, hardware.sim.seconds(), 0.3);
        double before = hardware.truePose().distanceTo(START);
        pass(1);
        assertTrue(before > 5 && hardware.truePose().distanceTo(START) < before + 12); // it only rolls out
    }

    /** Somebody gets the robot ready only after waitForStart(). It drives nevertheless, but later than it could. */
    @Test
    public void saysThatItStartsTooLate() throws ReflectiveOperationException {
        Linear auto = new Linear();
        isOnField(auto, 3);
        java.lang.reflect.Field started = LinearOpMode.class.getSuperclass().getSuperclass().getDeclaredField("isStarted");
        started.setAccessible(true);
        started.set(auto, true);
        runLinear(auto, 0, 20);
        assertTrue(auto.done);
        assertEquals(0, hardware.truePose().distanceTo(BACK.end()), 0.5);
        assertTrue(auto.robot.problems().toString(), auto.robot.problems().toString().contains("call robot.init(...) before waitForStart()."));
    }

    // ---- Driver control --------------------------------------------------------------------------------------

    private static final class Driving extends OpMode {
        final Robot robot = new Robot();
        Runnable ownCode = () -> {};

        @Override
        public void init() {
            robot.init(this);
            robot.driveWith(gamepad1);
        }

        @Override
        public void init_loop() {
            robot.update();
        }

        @Override
        public void loop() {
            robot.update();
            robot.driveWith(gamepad1); // once would be enough, but this must not hurt either
            ownCode.run();
        }
    }

    @Test
    public void driverHasTheSticksFromStartOn() {
        Machine auto = new Machine();
        isOnField(auto, 4);
        run(auto, 2, () -> auto.state == 2, 15);
        pass(0.5);
        Driving driving = new Driving();
        begins(driving);
        driving.gamepad1.left_stick_y = -1; // already before START
        fastest = 0;
        Pose before = hardware.truePose();
        run(driving, 1, () -> false, 0.6);
        assertTrue(fastest + " in/s before START", fastest < 0.5);
        Pose after = hardware.truePose();
        assertTrue(before + " to " + after, after.y - before.y > 8); // up on the stick is away from the red driver
        assertEquals(0, driving.robot.pose().distanceTo(after), 1); // it went on from where the autonomous had ended
        assertTrue(driving.robot.problems().toString(), driving.robot.problems().isEmpty());
    }

    // ---- Mistakes ---------------------------------------------------------------------------------------------

    private static void says(String what, Runnable wrong) {
        try {
            wrong.run();
        } catch (IllegalStateException e) {
            assertTrue(e.getMessage(), e.getMessage().contains(what));
            return;
        }
        fail("Nobody has said: " + what);
    }

    @Test
    public void saysWhatIsWrongWithTheCode() {
        Driving opMode = new Driving();
        isOnField(opMode, 1);
        Robot robot = opMode.robot;
        says("Call robot.init(this) before robot.update()", robot::update);
        says("Call robot.init(this) before robot.waitSeconds(...)", () -> robot.waitSeconds(1));
        says("call robot.init(this) first", () -> robot.run(Commands.waitSeconds(1)));
        opMode.init();
        says("Each OpMode needs a new one", () -> robot.init(opMode));
        says("waitForStart() is only for a LinearOpMode", robot::waitForStart);
        says("waitSeconds(...) is only for a LinearOpMode", () -> robot.waitSeconds(1));
        says("runAndWait(...) is only for a LinearOpMode", () -> robot.runAndWait(robot.lift.to(3)));
        says("A command has called robot.update()", () -> robot.run(Commands.run(robot::update)));
        robot.run(sequence(Commands.waitSeconds(0.1), Commands.run(robot::update)));
        says("A command has called robot.update()", () -> {
            for (int i = 0; i < 30; i++) opMode.init_loop();
        });

        Sleeps other = new Sleeps();
        says("Sleeps gets its robot ready by itself", () -> new Robot().init(other));
        OwnOpMode.elsewhere = null; // without a hardwareMap, as in the constructor of an OpMode
        says("Call robot.init(this) at the beginning of init()", () -> new Robot().init(opMode));
    }

    /** A robot that nobody has tuned must not drive, and the Driver Station has to say why. */
    @Test
    public void standsUntilItIsTuned() {
        Machine auto = new Machine();
        isOnField(auto, 1);
        hardware = new SimHardware(new SimConfig(), 1);
        hardware.place(START);
        posesAsReal = true;
        run(auto, 1, () -> false, 3);
        assertEquals(0, hardware.truePose().distanceTo(START), 0.1);
        assertTrue(auto.robot.status(), auto.robot.status().contains("Run \"Lodestar 1: Auto Tune\" first"));
        List<String> problems = auto.robot.problems();
        assertEquals(problems.toString(), 1, problems.size());
        assertEquals(auto.robot.status(), problems.get(0));
    }

    // ---- Code that keeps the robot waiting ------------------------------------------------------------------

    /** How far the robot has been from its path. */
    private static final class Off {
        private double most;

        void look(LodestarRobot robot, SimHardware hardware) {
            Path path = robot.drive.follower().path();
            if (path == null) return;
            Pose is = hardware.truePose();
            double off = Double.MAX_VALUE;
            for (int i = 0; i <= 200; i++) off = Math.min(off, path.poseAt(i / 200.0).distanceTo(is));
            most = Math.max(most, off);
        }
    }

    private final Set<String> slept = new HashSet<>();

    /** The team's code takes a tenth of a second for this answer, the first time that somebody asks. The robot has to go on after a fiftieth. */
    private <T> T slowly(String what, T answer) {
        if (!slept.add(what)) return answer;
        pass(0.1);
        assertTrue(what + ": the robot has gone on alone for " + field.robot.isAloneFor() + " s", field.robot.isAloneFor() > 0.05);
        return answer;
    }

    /** At each moment, Lodestar knows whether the team's code runs or its own. If it ever got that wrong, the robot would stand still for longer. */
    @Test
    public void goesOnWhereverTheCodeSleeps() {
        Machine auto = new Machine();
        isOnField(auto, 1);
        Robot robot = auto.robot;
        Path further = Path.from(BACK.end()).lineTo(-40, -20).build();
        Pose place = Pose.of(-30, -10, 45);
        Map<String, Runnable> calls = new LinkedHashMap<>();
        calls.put("update", robot::update);
        calls.put("run a command", () -> robot.run(robot.lift.to(5)));
        calls.put("the same again", () -> robot.run(robot.lift.to(5)));
        calls.put("follow", () -> robot.run(robot.drive.follow(further)));
        calls.put("cancel", () -> robot.scheduler().cancel(robot.scheduler().using(robot.drive)));
        calls.put("cancel nothing", () -> robot.scheduler().cancel(robot.lift.to(3)));
        calls.put("start a command", () -> robot.scheduler().start(robot.drive.turnTo(30)));
        calls.put("take over", () -> robot.scheduler().takeOverFrom(robot.scheduler().using(robot.drive)));
        calls.put("hold", () -> robot.run(robot.drive.holdPosition()));
        calls.put("stop", () -> robot.run(robot.drive.stop()));
        calls.put("cancel all", () -> robot.scheduler().cancelAll());
        calls.put("home", () -> robot.run(robot.lift.homeAgainstStop(-0.1, 0)));
        calls.put("home at a sensor", () -> robot.run(robot.lift.homeAt(robot.bottom, -0.1, 0)));
        calls.put("sensor", () -> assertFalse(robot.bottom.sees() || robot.bottom.inches() < 100));
        calls.put("when idle", () -> robot.scheduler().whenIdle(robot.launcher, robot.launcher.spin(1000)));
        calls.put("ask", () -> assertNotNull(robot.status() + robot.problems() + robot.drive.isBusy() + robot.pose()));
        calls.put("set", () -> {
            robot.drive.setPose(robot.pose());
            robot.drive.setHeading(robot.pose().headingDegrees());
            robot.lift.aim(4);
            robot.launcher.set(2000);
        });
        calls.put("nowhere", () -> robot.run(robot.drive.goTo(() -> null)));
        // The code of the team that Lodestar runs.
        calls.put("a sequence", () -> robot.run(sequence(Commands.run(() -> slowly("run", 0)), waitUntil(() -> slowly("waitUntil", true)),
                either(() -> slowly("either", true), Commands.run(() -> {}), Commands.run(() -> {})), defer(() -> slowly("defer", Commands.run(() -> {}))),
                waitSeconds(() -> slowly("waitSeconds", 0.0)), robot.lift.follow(() -> 5).timeout(() -> slowly("timeout", 0.1)),
                robot.lift.follow(() -> 6).until(() -> slowly("until", true)))));
        calls.put("a command", () -> robot.run(new Command() {
            @Override
            protected void start() {
                slowly("start", 0);
            }

            @Override
            protected void run() {
                slowly("run of a command", 0);
            }

            @Override
            protected boolean isDone() {
                return slowly("isDone", true);
            }

            @Override
            protected void end(boolean interrupted) {
                slowly("end", 0);
            }
        }));
        calls.put("a button", () -> robot.scheduler().when(() -> slowly("condition", true)).onPress(Commands.run(() -> slowly("button", 0))));
        calls.put("a lift", () -> robot.run(robot.lift.follow(() -> slowly("follow a goal", 6.0))));
        calls.put("a lift by hand", () -> robot.run(robot.lift.manual(() -> slowly("manual", 0.1))));
        calls.put("sticks", () -> robot.run(robot.drive.sticks(() -> slowly("forward", 0.0), () -> slowly("left", 0.0), () -> slowly("turn", 0.0))
                .speed(() -> slowly("speed", 0.5)).aimAt(() -> slowly("aimAt", new Vec2(0, 0)), 0)));
        calls.put("a path", () -> robot.run(robot.drive.follow(Path.from(robot.pose()).lineTo(-30, 0).doAt(0.5, () -> slowly("doAt", 0)).build())));
        calls.put("a place", () -> robot.run(robot.drive.goTo(() -> slowly("goTo", place))));
        Iterator<Map.Entry<String, Runnable>> all = calls.entrySet().iterator();
        double[] next = {0};
        auto.ownCode = () -> {
            if (hardware.sim.seconds() < next[0] || !all.hasNext()) return;
            Map.Entry<String, Runnable> call = all.next();
            call.getValue().run();
            slowly(call.getKey(), 0);
            next[0] = hardware.sim.seconds() + 1.5;
        };
        run(auto, 2, () -> !all.hasNext() && hardware.sim.seconds() > next[0], 60);
        assertEquals(slept.toString(), calls.size() + 22, slept.size());
        assertEquals(0, hardware.truePose().distanceTo(place), 0.5);
    }

    /** The code sleeps once, for up to three seconds, somewhere on the way. */
    @Test
    public void staysOnItsPathWhileTheCodeSleeps() {
        for (long day = 1; day <= 6; day++) {
            Machine auto = new Machine();
            isOnField(auto, day);
            double sleeps = 0.2 + 0.4 * day, at = 2.4 + 0.25 * day;
            boolean[] slept = {false};
            Off off = new Off();
            auto.ownCode = () -> {
                off.look(auto.robot, hardware);
                if (hardware.sim.seconds() < at || slept[0]) return;
                assertTrue(speed() > 15);
                for (int i = 0; i < 100; i++) {
                    pass(sleeps / 100);
                    off.look(auto.robot, hardware);
                }
                slept[0] = true;
            };
            run(auto, 2, () -> auto.state == 2, 25);
            String when = "slept " + sleeps + " s on day " + day;
            assertEquals(when, 2, auto.state);
            assertTrue(when + ", off its path by " + off.most + " in", off.most < 1.5);
            assertEquals(when, 0, hardware.truePose().distanceTo(BACK.end()), 0.5);
            assertTrue(auto.robot.problems().toString(), auto.robot.problems().isEmpty());
        }
    }

    /** Code that is slow in every loop, for example because it looks for something in a picture. */
    @Test
    public void slowCodeDoesNotMatter() {
        for (double slow : new double[] {0.05, 0.12, 0.3}) {
            Machine auto = new Machine();
            isOnField(auto, 1);
            Off off = new Off();
            auto.ownCode = () -> {
                pass(slow);
                off.look(auto.robot, hardware);
            };
            run(auto, 2, () -> auto.state == 2, 25);
            assertEquals(2, auto.state);
            assertTrue(slow + " s in each loop, off its path by " + off.most + " in", off.most < 2);
            assertEquals(0, hardware.truePose().distanceTo(BACK.end()), 0.5);
            assertTrue(auto.robot.problems().toString(), auto.robot.problems().isEmpty());
        }
    }

    /** A mechanism that a team has written, with the same mistake. It may not keep the wheels from doing their work either. */
    @Test
    public void staysOnItsPathWhileAMechanismSleeps() {
        Machine auto = new Machine();
        isOnField(auto, 1);
        int[] updates = {0, 0};
        auto.robot.adds(new Mechanism("feeder") {
            @Override
            protected void connect(Devices devices) {}

            @Override
            protected void update(double dt) {
                updates[0]++;
                if (hardware.sim.seconds() < 3 || updates[1] > 0) return;
                updates[1] = updates[0];
                assertTrue(speed() > 15);
                pass(1.5);
                assertEquals("while it still sleeps", updates[1], updates[0]);
            }
        });
        Off off = new Off();
        auto.ownCode = () -> off.look(auto.robot, hardware);
        run(auto, 2, () -> auto.state == 2, 25);
        assertEquals(2, auto.state);
        assertTrue(off.most + " in", off.most < 1.5);
        assertEquals(0, hardware.truePose().distanceTo(BACK.end()), 0.5);
        assertTrue(updates[0] > updates[1] + 200);
        List<String> problems = auto.robot.problems();
        assertEquals(problems.toString(), 1, problems.size());
        assertTrue(problems.get(0), problems.get(0).startsWith("update() of \"feeder\" took 1.5 seconds. It runs in every loop, so it has to return"));
    }

    /** This one takes its time in every loop, also before START. So the program is somewhere in the middle of a loop when START comes. */
    @Test
    public void startsWhileAMechanismIsBusy() throws Exception {
        for (int day = 1; day <= 6; day++) {
            Machine auto = new Machine();
            isOnField(auto, day);
            hardware.logs = new MemoryLogs(1);
            auto.robot.adds(new Mechanism("feeder") {
                @Override
                protected void connect(Devices devices) {}

                @Override
                protected void update(double dt) {
                    pass(0.05);
                    if (field.started || hardware.sim.seconds() < 2) return;
                    field.started = true;
                    pass(0.05);
                    hardware.sim.bump(4, 0, 0); // somebody has let go of the robot only now
                    hardware.advance(0.02);
                }
            });
            auto.init();
            while (!field.started) auto.init_loop();
            auto.start();
            while (auto.state < 2 && hardware.sim.seconds() < 20) auto.loop();
            auto.stop();
            field.it.end();
            assertEquals("day " + day, 2, auto.state);
            assertEquals("day " + day, 0, hardware.truePose().distanceTo(BACK.end()), 1);
            String log = hardware.logs.read(hardware.logs.names().get(0)), after = log.substring(log.indexOf("START"));
            assertFalse("The log says that the robot waits for START, although it drives", after.contains("WAIT") || after.contains("READY"));
        }
    }

    /** The dashboard draws the paths. While the program plans one more, another thread may be doing that. */
    @Test
    public void plansAPathWhileSomebodyLooksAtTheOthers() {
        Machine auto = new Machine();
        isOnField(auto, 1);
        auto.init();
        Drive drive = auto.robot.drive;
        int before = drive.plannedPaths().size(), seen = 0;
        for (Path each : drive.plannedPaths()) {
            drive.follow(BACK);
            drive.follow(each);
            seen++;
        }
        assertEquals(before, seen);
        assertEquals(before + 1, drive.plannedPaths().size());
        field.it.end();
    }

    /** An error in a mechanism, while the program sleeps. The program has to hear about it as if it had happened in its own loop. */
    @Test
    public void hearsOfAnErrorThatHappensMeanwhile() {
        Machine auto = new Machine();
        isOnField(auto, 1);
        boolean[] stopped = {false};
        auto.robot.adds(new Mechanism("feeder") {
            @Override
            protected void connect(Devices devices) {}

            @Override
            protected void update(double dt) {
                if (hardware.sim.seconds() > 3.5) throw new IllegalStateException("the feeder is full");
            }

            @Override
            protected void stop() {
                stopped[0] = true;
            }
        });
        double[] speeds = {0, 0};
        auto.ownCode = () -> {
            if (hardware.sim.seconds() < 3) return;
            speeds[0] = speed();
            pass(1.5);
            assertTrue(stopped[0]);
            speeds[1] = speed();
        };
        try {
            run(auto, 2, () -> auto.state == 2, 25);
            fail();
        } catch (IllegalStateException e) {
            assertEquals("the feeder is full", e.getMessage());
        }
        assertTrue(speeds[0] + " in/s", speeds[0] > 15);
        assertEquals(0, speeds[1], 0.5); // nobody lets the robot drive on for a second after that
    }

    /** Somebody presses STOP while the program sleeps in loop(), so it can't end. */
    @Test
    public void stopsAtStopAlthoughTheCodeSleeps() {
        Machine auto = new Machine();
        isOnField(auto, 1);
        double[] speeds = new double[3];
        auto.ownCode = () -> {
            if (hardware.sim.seconds() < 3 || speeds[0] != 0) return;
            speeds[0] = speed();
            pass(0.5);
            speeds[1] = speed();
            field.over = true;
            pass(0.6);
            speeds[2] = speed();
        };
        run(auto, 2, () -> speeds[0] != 0, 25);
        assertTrue(speeds[0] + " in/s", speeds[0] > 15);
        assertTrue(speeds[1] + " in/s", speeds[1] > 15);
        assertEquals(0, speeds[2], 0.5);
        assertEquals(0, hardware.motor("launcher").ticksPerSecond(), 2500); // it runs out by itself
    }

    /** The team has forgotten robot.update(). */
    @Test
    public void saysThatNobodyCallsUpdate() {
        for (double seconds : new double[] {2.5, 5}) {
            OpMode auto = new OpMode() {
                private final Robot robot = new Robot();

                @Override
                public void init() {
                    robot.init(this, START);
                }

                @Override
                public void init_loop() {
                    pass(LOOP);
                }

                @Override
                public void start() {
                    robot.run(sequence(robot.drive.follow(OUT), robot.lift.to(10)));
                }

                @Override
                public void loop() {
                    pass(LOOP);
                }
            };
            isOnField(auto, 1);
            run(auto, 2, () -> false, seconds);
            if (seconds < 3) assertTrue(field.robot.problems().toString(), field.robot.problems().isEmpty());
        }
        List<String> problems = field.robot.problems();
        assertEquals(problems.toString(), 1, problems.size());
        assertEquals("robot.update() has not been called for 3 seconds, so no command can begin or end. Call it once in each loop(), and don't"
                + " let loop() wait for anything.", problems.get(0));
        assertEquals(0, hardware.truePose().distanceTo(OUT.end()), 0.5); // the path is Lodestar's own
    }

    /** Nobody ever calls update(). A linear OpMode only starts something and sleeps until it is done. */
    @Test
    public void drivesAloneWhileTheCodeSleeps() {
        LinearOpMode auto = new LinearOpMode() {
            @Override
            public void runOpMode() {
                Robot robot = new Robot();
                robot.init(this, START);
                pass(1.5); // it waits for START in FIRST's way
                field.started = true;
                robot.run(robot.drive.follow(OUT));
                robot.run(robot.launcher.spin(3000));
                pass(4);
                assertEquals(0, hardware.truePose().distanceTo(OUT.end()), 0.5);
                assertEquals(3000, robot.launcher.rpm(), 60);
                robot.run(robot.drive.follow(BACK));
                robot.run(robot.lift.to(20));
                pass(4);
                assertEquals(20, robot.lift.position(), 0.5);
                assertTrue(robot.problems().toString(), robot.problems().isEmpty());
            }
        };
        isOnField(auto, 1);
        fastest = 0;
        runThrough(auto);
        assertTrue(fastest + " in/s before START", fastest < 0.5);
        assertEquals(0, hardware.truePose().distanceTo(BACK.end()), 0.5);
    }

    private void runThrough(LinearOpMode opMode) {
        try {
            opMode.runOpMode();
        } catch (InterruptedException e) {
            throw new IllegalStateException(e);
        }
        field.it.end();
    }

    /** Then nobody looks at the sticks any more, and the driver may have let go of them. */
    @Test
    public void stopsWhenDriverControlSleeps() {
        Driving driving = new Driving();
        isOnField(driving, 1);
        double[] speeds = new double[3];
        driving.ownCode = () -> {
            if (hardware.sim.seconds() < 2 || speeds[0] != 0) return;
            speeds[0] = speed();
            pass(0.2);
            speeds[1] = speed();
            pass(0.8);
            speeds[2] = speed();
        };
        driving.gamepad1.left_stick_y = -0.8f;
        run(driving, 1, () -> false, 3);
        assertTrue(speeds[0] + " in/s", speeds[0] > 25);
        assertTrue(speeds[1] + " in/s after 0.2 s", speeds[1] > 0.8 * speeds[0]);
        assertEquals(0, speeds[2], 0.5);
        assertTrue(speed() + " in/s after that", speed() > 25);
        List<String> problems = driving.robot.problems();
        assertEquals(problems.toString(), 1, problems.size());
        assertTrue(problems.get(0), problems.get(0).startsWith("Nobody has looked at the sticks for 1.0 seconds, so the robot has stopped."));
    }

    /** The most common mistake of all, in a program of Lodestar's own kind. */
    private final class Sleeps extends LodestarAuto {
        final Robot robot = use(new Robot());

        @Override
        protected Pose startPose() {
            return START;
        }

        @Override
        protected Command plan() {
            return robot.drive.follow(OUT).with(sequence(waitSeconds(0.5), run(() -> pass(1)).named("score")));
        }
    }

    @Test
    public void staysOnItsPathWhileACommandSleeps() {
        Sleeps auto = new Sleeps();
        isOnField(auto, 1);
        field = new Field(null);
        auto.robot.connect(hardware);
        field.robot = auto.robot;
        auto.prepare();
        for (int i = 0; i < 150; i++) {
            auto.tickBeforeStart();
            pass(LOOP);
        }
        field.started = true;
        auto.startPressed();
        double began = hardware.sim.seconds();
        Off off = new Off();
        for (int i = 0; i < 1000 && !auto.isFinished(); i++) {
            auto.tick();
            pass(LOOP);
            off.look(auto.robot, hardware);
        }
        auto.robot.close();
        assertTrue(auto.isFinished());
        assertEquals(OUT.toString(), 2.6, hardware.sim.seconds() - began, 0.3); // no slower than without that
        assertTrue(off.most + " in", off.most < 1.5);
        assertEquals(0, hardware.truePose().distanceTo(OUT.end()), 0.5);
        List<String> problems = auto.robot.problems();
        assertEquals(problems.toString(), 1, problems.size());
        assertTrue(problems.get(0), problems.get(0).startsWith("The command \"score\" took 1.0 seconds for one step."));
    }
}
