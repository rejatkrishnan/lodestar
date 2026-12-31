package io.github.rejatkrishnan.lodestar.ftc;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotSame;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import io.github.rejatkrishnan.lodestar.Drive;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.mechanism.PositionMotor;
import io.github.rejatkrishnan.lodestar.mechanism.Sensor;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.season.Game;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.io.File;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import lodestar.Auto;
import lodestar.MyRobot;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.junit.After;
import org.junit.Before;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

/** The dashboard lets a program of the robot drive a simulated one. Nothing real may move then, and a match may never begin like that. */
public class DryRunTest {
    private static final Pose START = Pose.of(-60, -20, 0);
    private static final Pose END = Pose.of(-10, 20, 90);

    @Rule
    public final TemporaryFolder hub = new TemporaryFolder();

    private final PretendApp app = new PretendApp();
    private final DryRun page = DryRun.get(); // what the page's buttons do

    private static RobotCalibration tuning;

    /** What happens in a program. It has to be static, because the app makes a new program each time. */
    private static volatile OpMode program;
    private static volatile Robot robot;
    private static volatile Runnable everyLoop;
    private static volatile String liftName;
    private static volatile Game game; // null if the robot doesn't say which one it plays
    private static volatile boolean covered; // somebody holds a hand in front of the real beam

    static final class Robot extends LodestarRobot {
        final PositionMotor lift = add(PositionMotor.lift(liftName).ticksPerUnit(100).limits(0, 30));
        final Sensor beam = add(new Sensor("beam"));

        Robot() {
            motors("fl", "fr", "bl", "br");
            threeWheels("left", "right", "strafe", OdometryPod.GOBILDA_4_BAR);
            hideDashboard();
            if (game != null) game(game);
            robot = this;
        }
    }

    /** One of Lodestar's own programs. */
    private static final class Red extends LodestarAuto {
        private final Robot robot = use(new Robot());

        Red() {
            program = this;
        }

        @Override
        protected Pose startPose() {
            return START;
        }

        @Override
        protected Command plan() {
            Path path = Path.from(START).lineTo(-30, -20).curveTo(-10, -20, -10, 0).lineTo(END.x, END.y).turnTo(90).build();
            return robot.drive.follow(path).with(robot.lift.to(12));
        }

        @Override
        protected void everyLoop() {
            everyLoop.run();
        }

        @Override
        protected void show(Telemetry telemetry) {
            telemetry.addLine("The lift is up");
        }
    }

    /** One that a team has written in its own way, with a servo of its own. */
    private static final class Own extends OpMode {
        private final Robot robot = new Robot();
        private Servo claw;

        @Override
        public void init() {
            program = this;
            claw = hardwareMap.get(Servo.class, "claw");
            robot.init(this, START);
        }

        @Override
        public void init_loop() {
            robot.update();
            telemetry.addLine(robot.status());
        }

        @Override
        public void start() {
            claw.setPosition(0.8);
            robot.run(robot.drive.goTo(END));
        }

        @Override
        public void loop() {
            robot.update();
            everyLoop.run();
            telemetry.addData("Claw", claw.getPosition());
        }
    }

    /** One without any robot from Lodestar. */
    private static final class Plain extends LinearOpMode {
        static DcMotorEx kept; // many teams keep their motors like this

        @Override
        public void runOpMode() {
            program = this;
            if (kept == null) kept = hardwareMap.get(DcMotorEx.class, "lift");
            waitForStart();
            kept.setPower(0.5);
            while (opModeIsActive()) everyLoop.run();
        }
    }

    /** All programs from FIRST's Blocks editor are of a class with this name, and the app uses the same object for each run. */
    private static final class BlocksOpMode extends LinearOpMode {
        @Override
        public void runOpMode() {
            program = this;
            Auto.startAt(this, -60, -20, 0, false);
            Auto.waitForStart(this);
            Auto.driveTo(this, END.x, END.y, 90, true);
        }
    }

    /** The first program after the robot has been switched on needs a while until it gets to its robot. */
    private static final class Slow extends LinearOpMode {
        @Override
        public void runOpMode() {
            program = this;
            everyLoop.run();
            Robot its = new Robot();
            its.init(this, START);
            its.waitForStart();
        }
    }

    /** The one that says what the robot has. */
    private static final class Describes extends LinearOpMode {
        @Override
        public void runOpMode() {
            program = this;
            MyRobot.motors(this, "fl", "fr", "bl", "br");
            MyRobot.driveEncoders(this);
            MyRobot.save(this);
        }
    }

    @Before
    public void aRobotIsSwitchedOn() {
        TestRobot.restartApp();
        everyLoop = () -> {};
        liftName = "lift";
        game = null;
        Plain.kept = null;
        program = null;
        robot = null;
        FirstApp.another = app;
        if (tuning == null) tuning = TestRobot.tune(new TestRobot(true, false), new SimHardware(new SimConfig(), 1)).result();
        app.tuning = tuning;
        String[] motors = {"fl", "fr", "bl", "br", "lift", "left", "right", "strafe"};
        for (String each : motors) app.robot.dcMotor.put(each, app.robot.device(DcMotorEx.class));
        app.robot.servo.put("claw", app.robot.device(Servo.class));
        covered = false;
        app.robot.digitalChannel.put("beam", app.robot.device(DigitalChannel.class, "getState", (Supplier<Object>) () -> !covered));
        app.register("RED", true, () -> with(new Red()));
        app.register("Own", true, () -> with(new Own()));
        app.register("Plain", false, () -> with(new Plain()));
        app.register("Other", false, () -> with(new Plain()));
        app.register("Drives", false, () -> with(new Drives()));
        OpMode blocks = with(new BlocksOpMode());
        app.register("Blocks", true, () -> blocks);
        app.register(TuningOpModes.AUTO_TUNE, false, () -> with(new Plain()));
        app.register(TuningOpModes.WEB_PAGES, false, () -> with(new Plain()));
        TuningOpModes.maker = Robot::new;
        BlocksRobot.folder = hub.getRoot();
        page.look();
    }

    private OpMode with(OpMode opMode) {
        opMode.telemetry = app.telemetry();
        return opMode;
    }

    @After
    public void everythingIsAsBefore() throws InterruptedException {
        app.close();
        FirstApp.another = null;
        TuningOpModes.maker = null;
        BlocksRobot.folder = null;
        DryRun.startOver();
        assertEquals("[]", app.errors.toString());
    }

    /** Waits until something is true. Two minutes on the clock take 3 s, or 20 if the computer has a lot to do, and some computers are far slower. */
    private static void until(String what, BooleanSupplier isTrue) {
        long end = System.nanoTime() + 300000000000L;
        while (!isTrue.getAsBoolean()) {
            if (System.nanoTime() > end) fail("Not yet: " + what);
            try {
                Thread.sleep(1);
            } catch (InterruptedException e) {
                throw new IllegalStateException(e);
            }
        }
    }

    private void isReady() {
        until("ready", () -> robot != null && robot.stage().equals("Ready for START"));
    }

    private void isThere() {
        until("there", () -> robot.isStarted() && robot.pose().distanceTo(END) < 1 && robot.scheduler().running().isEmpty());
    }

    private void isStill() {
        until("stopped", () -> app.active() == null && page.now() == null);
    }

    /** What a real motor or servo has done. */
    private String moved() {
        return app.robot.moved().toString();
    }

    @Test
    public void offersTheProgramsThatNeedNoRobot() {
        assertEquals("{Blocks=true, Drives=false, Other=false, Own=true, Plain=false, RED=true}", page.programs().toString());
        assertNull(page.now());
        assertNull(page.says());
        assertEquals("[]", page.troubles().toString());
    }

    @Test
    public void anAutonomousDrivesWhileTheRobotStandsStill() {
        assertNull(page.init("RED"));
        assertEquals("RED", page.now());
        assertFalse(page.isStarted());
        assertEquals("DRY RUN of \"RED\". It drives a simulated robot on the dashboard. This robot does not move.", app.sign);
        assertTrue(app.locked);
        isReady();
        assertTrue(robot.hardware().isSimulated());
        assertEquals(0, robot.hardware().truePose().distanceTo(START), 0.5);

        assertNull(page.start());
        until("started", page::isStarted);
        isThere();
        assertEquals(0, robot.hardware().truePose().distanceTo(END), 0.5);
        assertEquals(12, robot.lift.position(), 0.5);
        assertTrue(app.locked);
        assertTrue(app.said.toString(), app.said.contains("Dry run"));
        until("shown", () -> app.said.contains("The lift is up"));

        assertNull(page.stop());
        isStill();
        assertNull(app.sign);
        assertNull(page.says());
        assertEquals("[]", page.troubles().toString());
        assertEquals("[INIT RED, START RED, STOP RED]", app.happened.toString());
        assertEquals("[]", moved());
        assertEquals("[]", app.warnings.toString());
        String log = app.dryRuns.names().get(0);
        assertTrue(log, log.endsWith("-run"));
        assertTrue(app.dryRuns.read(log), app.dryRuns.read(log).contains("Dry run of RED"));
        assertNull("the real robot has not been there", Drive.rememberedPose(60));
    }

    /** The simulated robot drives, and somebody holds a hand in front of a sensor of the real one. */
    @Test
    public void theRealSensorsStillSee() {
        page.init("RED");
        isReady();
        assertFalse(robot.beam.saw());
        page.start();
        until("started", page::isStarted);
        covered = true;
        until("seen", robot.beam::saw);
        covered = false;
        until("gone", () -> !robot.beam.saw());
        page.stop();
        isStill();
        assertEquals("[]", moved());
        assertEquals("[]", page.troubles().toString());
    }

    @Test
    public void initOnTheDriverStationMeansTheRobotItself() {
        page.init("Plain");
        until("begun", () -> program != null);
        assertNotSame(app.robot, program.hardwareMap);
        page.stop();
        isStill();
        program = null;
        Plain.kept = null;
        app.pressInit("Plain");
        until("begun", () -> program != null);
        assertSame(app.robot, program.hardwareMap);
        assertNull(page.now());
        assertNull(app.sign);
        assertFalse(app.locked);
        assertEquals("\"Plain\" runs on the robot. Press STOP on the Driver Station first.", page.init("RED"));
        assertEquals("There is no dry run to start.", page.start());
        assertEquals("There is no dry run. Only the Driver Station can stop the robot itself.", page.stop());
        assertEquals("[]", moved());
        app.start();
        until("moving", () -> moved().equals("[DcMotorEx.setPower]"));
        assertEquals("Plain", app.activeName());
    }

    @Test
    public void programsThatATeamAlreadyHasWorkTheSame() {
        page.init("Own");
        isReady();
        page.start();
        isThere();
        assertEquals(0, robot.hardware().truePose().distanceTo(END), 0.5);
        until("shown", () -> app.said.contains("Claw : 0.8"));
        Telemetry copy = program.telemetry;
        page.stop();
        isStill();
        assertNotSame("the page has seen it, too", copy, program.telemetry);
        assertEquals("the telemetry of the Driver Station", program.telemetry.toString());
        assertEquals("[]", page.troubles().toString());
        assertEquals("[]", moved());
    }

    /** This one goes straight to a place where a side of the HIVE's frame is. Nobody has to break a robot to find that out. */
    @Test
    public void saysWhatTheRobotDroveInto() {
        game = new Biobuzz();
        page.init("Own");
        isReady();
        page.start();
        until("it hits something", () -> !page.troubles().isEmpty());
        String hit = page.troubles().get(0);
        assertTrue(hit, hit.matches("After \\d+\\.\\d s, the robot drove into the HIVE frame at \\d+ in/s\\. It was at x .+, y .+ then\\."));
        page.stop();
        isStill();
        assertEquals("the page still says it afterwards", hit, page.troubles().get(0));
    }

    @Test
    public void programsMadeOfBlocksWorkTheSame() {
        for (int run = 0; run < 2; run++) {
            page.init("Blocks");
            until("begun", () -> program != null);
            HardwareMap its = program.hardwareMap;
            assertNotSame(app.robot, its);
            page.start();
            isStill(); // it ends by itself
            assertEquals("[]", page.troubles().toString());
            program = null;
        }
        assertEquals("[INIT Blocks, START Blocks, STOP Blocks, INIT Blocks, START Blocks, STOP Blocks]", app.happened.toString());
        assertEquals("[]", moved());
        app.pressInit("Blocks");
        until("begun", () -> program != null);
        assertSame(app.robot, program.hardwareMap);
        assertEquals("the telemetry of the Driver Station", program.telemetry.toString());
        app.errors.clear(); // there are no hubs in this robot
    }

    /** Driver control, with a button of its own. */
    private static final class Drives extends LodestarTeleOp {
        private final Robot robot = use(new Robot());

        Drives() {
            program = this;
        }

        @Override
        protected void bindings() {
            driveWith(gamepad1);
            when(() -> gamepad1.a).onPress(robot.lift.to(5));
        }
    }

    @Test
    public void theGamepadsOfTheDriverStationDriveIt() {
        page.init("RED");
        isReady();
        page.start();
        isThere();
        page.stop();
        isStill();
        robot = null;

        page.init("Drives");
        isReady();
        Pose from = robot.hardware().truePose();
        assertEquals("driver control goes on where the last one has ended", 0, from.distanceTo(END), 0.5);
        page.start();
        until("started", () -> robot.isStarted());
        program.gamepad1.left_stick_y = -1; // away from the red driver
        program.gamepad1.a = true;
        until("driving", () -> robot.hardware().truePose().y > from.y + 12);
        until("up", () -> Math.abs(robot.lift.position() - 5) < 0.5);
        assertEquals(from.x, robot.hardware().truePose().x, 1);
        page.stop();
        isStill();
        assertEquals("[]", page.troubles().toString());
        assertEquals("[]", moved());
    }

    @Test
    public void theDriverStationMayStartAndStopIt() {
        page.init("Plain");
        until("begun", () -> program != null);
        app.start();
        until("started", page::isStarted);
        app.pressStop();
        isStill();
        assertEquals("[INIT Plain, START Plain, STOP Plain]", app.happened.toString());
        assertEquals("[]", moved());
        assertNull(page.says());
    }

    /** Nobody may leave it on by mistake. */
    @Test
    public void endsWhenNobodyLooksAnyMore() {
        page.init("Drives");
        isReady();
        page.start();
        until("started", page::isStarted);
        app.pageIsOpen = false;
        isStill();
        assertEquals("The dry run has ended. Nobody looked at the dashboard any more.", page.says());
        assertNull(app.sign);
    }

    @Test
    public void endsWhenItsTimeIsOver() {
        page.init("RED");
        isReady();
        page.start();
        isStill();
        assertEquals("The dry run has ended. The 30 seconds of an autonomous are over.", page.says());
        assertEquals(0, robot.pose().distanceTo(END), 0.5);

        page.init("Plain");
        assertNull(page.says());
        isStill();
        assertEquals("The dry run has ended. Nobody has pressed START for two minutes.", page.says());
        assertEquals("[\"Plain\" drives no Lodestar robot, so there is nothing to see on the field. If it should, call robot.init(...) in it.]",
                page.troubles().toString());
    }

    @Test
    public void aProgramMayTakeItsTimeUntilItWantsItsRobot() {
        app.register("Slow", true, () -> with(new Slow()));
        page.look();
        everyLoop = () -> until("asked", () -> page.troubles().toString().startsWith("[\"Slow\" drives no Lodestar robot"));
        page.init("Slow");
        isReady();
        assertEquals("[]", page.troubles().toString());
    }

    /** After a competition, people may wonder where the page is. In a dry run it is there, but the program is the same. */
    @Test
    public void saysAtInitThatThePagesAreOff() {
        String off = "Lodestar's web pages are off. \"Lodestar 6: Web Pages On or Off\" switches them on.";
        page.init("RED");
        isReady();
        page.start();
        isThere();
        assertFalse(app.said.toString(), app.said.contains(off));
        app.hasPages = false;
        page.init("RED");
        isReady();
        until("said", () -> app.said.contains(off));
    }

    @Test
    public void saysWhichProgramsNeedTheRobotItself() {
        app.register("Describes", false, () -> with(new Describes()));
        page.look();
        page.init("Describes");
        long began = app.nanos();
        String why = "This program looks at the robot itself, so it can't do its work in a dry run. Press INIT for it on the Driver Station.";
        until("said", () -> app.said.contains(why));
        until("late", () -> app.nanos() - began > 5000000000L);
        assertEquals("[" + why + "]", page.troubles().toString());
        assertFalse(new File(hub.getRoot(), "robot.txt").exists());
        assertEquals("[]", moved());
    }

    @Test
    public void drivesATypicalRobotUntilTheRealOneIsTuned() {
        app.tuning = null;
        page.init("RED");
        isReady();
        assertEquals("The simulated robot is a typical one, not yours. This robot has not been tuned. Run \"Lodestar 1: Auto Tune\" first.", page.says());
        page.start();
        isThere();
        assertEquals(0, robot.hardware().truePose().distanceTo(END), 0.5);
        page.stop();
        isStill();
        assertNull(page.says());
        assertEquals("[]", page.troubles().toString());
    }

    @Test
    public void saysWhatWouldGoWrongOnTheRobot() {
        liftName = "lfit";
        page.init("RED");
        isReady();
        assertEquals("[INIT for the robot itself ends with this error: There is no motor called \"lfit\" in the robot configuration. Its motors: bl, br,"
                + " fl, fr, left, lift, right, strafe. Fix it in Robot.java, or in Configure Robot on the Driver Station.]", page.troubles().toString());
        page.start();
        isThere();
        page.stop();
        isStill();
        assertEquals(1, page.troubles().size());

        liftName = "lift";
        robot = null;
        everyLoop = () -> {
            throw new IllegalStateException("the claw is null");
        };
        page.init("Own");
        isReady();
        assertEquals("[]", page.troubles().toString());
        page.start();
        isStill();
        assertEquals("[The program has ended with an error. IllegalStateException: the claw is null]", page.troubles().toString());
        assertEquals("[java.lang.IllegalStateException: the claw is null]", app.errors.toString());
        app.errors.clear();
        assertNull(app.sign);
        assertEquals("[]", moved());
    }

    /** FIRST's app names the block. More than that would only confuse a team that has no Java. */
    @Test
    public void namesTheBlockThatHasFailed() {
        RuntimeException e = new RuntimeException("Fatal error occurred while executing the block labeled \"call Java method Auto.driveTo\".");
        e.setStackTrace(new StackTraceElement[] {new StackTraceElement("com.google.blocks.ftcrobotcontroller.runtime.BlocksOpMode",
                "handleFatalException", "BlocksOpMode.java", 169)});
        everyLoop = () -> {
            throw e;
        };
        page.init("Own");
        isReady();
        page.start();
        isStill();
        assertEquals("[The program has ended with an error. " + e.getMessage() + "]", page.troubles().toString());
        app.errors.clear();
    }

    /** Somebody wants to see it again, or has chosen the wrong one. */
    @Test
    public void theNextOneEndsTheLast() {
        page.init("RED");
        isReady();
        page.start();
        until("started", page::isStarted);
        Robot first = robot;
        assertNull(page.init("Own"));
        assertEquals("Own", page.now());
        assertFalse(page.isStarted());
        isReady();
        assertNotSame(first, robot);
        assertNull(page.init("Own"));
        assertEquals("[INIT RED, START RED, STOP RED, INIT Own, STOP Own, INIT Own]", app.happened.toString());
        page.stop();
        isStill();
        assertEquals("The robot has no program called \"Blue\" any more.", page.init("Blue"));
        assertEquals("The robot has no program called \"Lodestar 1: Auto Tune\" any more.", page.init(TuningOpModes.AUTO_TUNE));
        assertNull(app.active());
    }

    // ---- What may never happen --------------------------------------------------------------------------------

    /** Many teams keep their motors in static variables. */
    @Test
    public void aRealMotorFromBeforeStandsStill() {
        app.pressInit("Plain");
        until("begun", () -> Plain.kept != null);
        app.pressStop();
        isStill();
        program = null;
        page.init("Plain");
        until("begun", () -> program != null);
        page.start();
        until("started", page::isStarted);
        until("told", () -> app.robot.isLocked.getAsBoolean());
        page.stop();
        isStill();
        assertEquals("[]", moved());
        app.pressInit("Plain");
        app.start();
        until("moving", () -> moved().equals("[DcMotorEx.setPower]"));
    }

    @Test
    public void aPretendedMotorFromBeforeIsTheRealOneInTheNextMatch() {
        page.init("Plain");
        until("begun", () -> Plain.kept != null);
        page.start();
        until("told", () -> Plain.kept.getPower() == 0.5);
        page.stop();
        isStill();
        assertEquals("[]", moved());
        program = null;
        app.pressInit("Plain");
        until("begun", () -> program != null);
        app.start();
        until("moving", () -> moved().equals("[DcMotorEx.setPower]"));
        assertEquals("the real one", 7, Plain.kept.getPower(), 0);
    }

    /** FIRST's app gives START to whatever program is the next one. */
    @Test
    public void startFromThePageNeverStartsTheRobotItself() {
        page.init("RED");
        isReady();
        app.isBusy = true;
        app.pressInit("Plain");
        assertNull(page.start());
        app.isBusy = false;
        isStill();
        assertEquals("[INIT RED, STOP RED, INIT Plain, START Plain, STOP Plain]", app.happened.toString());
        assertEquals("[START came from the dashboard and was meant for a dry run, so this program has stopped. Press INIT again.]",
                app.warnings.toString());
        assertEquals("[]", moved());

        app.pressInit("Plain");
        until("begun", () -> "Plain".equals(app.activeName()));
        app.start();
        until("moving", () -> moved().equals("[DcMotorEx.setPower]"));
    }

    /** FIRST's app may have a lot to do just when somebody presses the button. */
    @Test
    public void neverReachesTheRobotItselfWhenItBeginsLate() {
        app.isBusy = true;
        assertEquals("The robot does not begin the program. Is there an error on the Driver Station?", page.init("Plain"));
        app.isBusy = false;
        until("begun", () -> program != null);
        assertNotSame(app.robot, program.hardwareMap);
        isStill();
        assertEquals("[INIT Plain, STOP Plain]", app.happened.toString());
        assertEquals("[The dashboard has asked for a dry run of this program some time ago. Was this INIT meant for the robot itself? Then press it"
                + " again.]", app.warnings.toString());

        program = null;
        app.pressInit("Plain");
        until("begun", () -> program != null);
        assertSame(app.robot, program.hardwareMap);
    }

    @Test
    public void theDriverStationIsQuicker() throws InterruptedException {
        app.isBusy = true;
        Thread presses = new Thread(() -> {
            until("asked", app::hasMoreToDo);
            app.pressInit("Other"); // at nearly the same moment
            app.isBusy = false;
        });
        presses.start();
        assertEquals("Somebody has pressed a button on the Driver Station just now, so there is no dry run.", page.init("Plain"));
        presses.join();
        until("begun", () -> "Other".equals(app.activeName()));
        app.pressStop();
        isStill();
        program = null;
        app.pressInit("Plain"); // what the page has asked for is forgotten
        until("begun", () -> program != null);
        assertSame(app.robot, program.hardwareMap);
    }

    @Test
    public void doesNotBeginWithoutALock() {
        app.canLock = false;
        assertEquals("A dry run needs a lock for motors, and this version of FIRST's app has none that Lodestar knows.", page.init("Plain"));
        assertNull(app.active());
        app.canLock = true;
        app.lockWorks = false;
        assertEquals("The dry run could not begin. IllegalStateException: FIRST's app did not lock the motors.", page.init("Plain"));
        isStill();
        assertNull("it has no motors at all", program == null ? null : program.hardwareMap);
        assertEquals("[]", moved());
        app.errors.clear();
    }

    @Test
    public void stopCountsEvenBeforeItHasBegun() throws InterruptedException {
        app.isBusy = true;
        Thread asks = new Thread(() -> page.init("Plain"));
        asks.start();
        until("asked", app::hasMoreToDo);
        assertNull(page.stop());
        app.isBusy = false;
        asks.join();
        isStill();
        assertEquals("[INIT Plain, STOP Plain]", app.happened.toString());
        assertEquals("[]", moved());
    }
}
