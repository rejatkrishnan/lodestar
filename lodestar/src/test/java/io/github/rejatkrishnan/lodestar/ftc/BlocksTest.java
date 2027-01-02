package io.github.rejatkrishnan.lodestar.ftc;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.GoBildaOdometryPods;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.PlainRobot;
import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.Words;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.hardware.CodeFiles;
import io.github.rejatkrishnan.lodestar.hardware.MissingDevices;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.mechanism.Mechanism;
import io.github.rejatkrishnan.lodestar.mechanism.PositionMotor;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.io.File;
import java.io.IOException;
import java.io.PrintWriter;
import java.lang.reflect.Field;
import java.lang.reflect.InvocationTargetException;
import java.lang.reflect.Method;
import java.lang.reflect.Modifier;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Scanner;
import java.util.Set;
import java.util.TreeSet;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import lodestar.Auto;
import lodestar.DriverControl;
import lodestar.Mechanisms;
import lodestar.MyPath;
import lodestar.MyRobot;
import lodestar.Place;
import org.firstinspires.ftc.robotcore.external.ExportClassToBlocks;
import org.firstinspires.ftc.robotcore.external.ExportToBlocks;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.junit.After;
import org.junit.Before;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

/** Teams put their programs together from blocks. FIRST's app calls the methods of the package {@code lodestar} then, one after another. */
public class BlocksTest {
    private static final double LOOP = 0.010;
    private static final Class<?>[] BLOCKS = {MyRobot.class, Auto.class, MyPath.class, DriverControl.class, Mechanisms.class, Place.class};

    @Rule
    public final TemporaryFolder hub = new TemporaryFolder();

    private SimHardware hardware;
    private RobotHardware found; // what the programs get to see of it
    private World world;
    private LinearOpMode opMode;
    private double startsAfter, endsAfter; // seconds of INIT and after START
    private double fastest; // before START
    private boolean isTuned = true; // each lift, arm and turret

    /** A program in FIRST's app. There, too, all of them are of a class with this name. */
    private static final class BlocksOpMode extends LinearOpMode {
        final Runnable blocks;

        BlocksOpMode(Runnable blocks) {
            this.blocks = blocks;
        }

        @Override
        public void runOpMode() {
            blocks.run();
        }
    }

    /** What FIRST's app does with it. */
    private final class World implements OwnOpMode.World {
        private final OwnOpMode it;
        private final LinearOpMode opMode;
        private final double startsAt = hardware.sim.seconds() + startsAfter, endsAt = startsAt + endsAfter;
        private LodestarRobot robot;

        World(OwnOpMode it, LinearOpMode opMode) {
            this.it = it;
            this.opMode = opMode;
        }

        @Override
        public RobotHardware hardware() {
            return found;
        }

        @Override
        public void connected(LodestarRobot its) {
            for (Mechanism m : its.mechanisms()) if (isTuned && m instanceof PositionMotor) ((PositionMotor) m).guessNumbers();
            hardware.matchMechanisms(its);
        }

        @Override
        public void begin(LodestarRobot its) {
            robot = its;
        }

        @Override
        public void beforeStart() {}

        @Override
        public boolean isStarted() {
            if (hardware.sim.seconds() >= startsAt) presses(opMode, "isStarted");
            return opMode.isStarted();
        }

        @Override
        public boolean isOver() {
            if (hardware.sim.seconds() >= endsAt) presses(opMode, "stopRequested");
            return opMode.isStopRequested();
        }

        @Override
        public void next() {
            pass(LOOP);
        }
    }

    /** Somebody presses START or STOP. */
    private static void presses(LinearOpMode opMode, String which) {
        try {
            Class<?> its = OpMode.class;
            while (!its.getSimpleName().equals("OpModeInternal")) its = its.getSuperclass();
            Field state = its.getDeclaredField(which);
            state.setAccessible(true);
            state.set(opMode, true);
        } catch (ReflectiveOperationException e) {
            throw new AssertionError(e);
        }
    }

    /** Time passes, whatever the program does meanwhile. */
    private void pass(double seconds) {
        for (double until = hardware.sim.seconds() + seconds; hardware.sim.seconds() < until - 1e-9; ) {
            hardware.advance(Math.min(LOOP, until - hardware.sim.seconds()));
            if (world.robot != null) world.robot.goOnAlone(!world.isOver());
            if (!world.isStarted()) fastest = Math.max(fastest, speed());
        }
    }

    private double speed() {
        Twist v = hardware.sim.trueVelocity();
        return Math.hypot(v.vx, v.vy);
    }

    @Before
    public void nobodyKnowsTheRobot() throws IOException {
        TestRobot.restartApp();
        BlocksRobot.folder = hub.getRoot();
        TuningOpModes.hardware = its -> found;
        OwnOpMode.elsewhere = (it, robot, which) -> world = new World(it, opMode);
        robot(1);
    }

    /** A new robot on a new day, which somebody has tuned already. */
    private void robot(long day) {
        hardware = new SimHardware(new SimConfig(), day);
        hardware.saveCalibration(TestRobot.tunedOnce());
        found = hardware;
    }

    @After
    public void everythingIsAsBefore() {
        OwnOpMode.elsewhere = null;
        BlocksRobot.folder = null;
        TuningOpModes.hardware = FtcHardware::new;
        Words.robotIsIn(null);
    }

    /** Runs a program with so many seconds of INIT and after START. */
    private void run(double before, double after, Runnable blocks) {
        opMode = new BlocksOpMode(blocks);
        opMode.telemetry = new Screen().over(null);
        opMode.gamepad1 = new Gamepad();
        fastest = 0;
        startsAfter = before;
        endsAfter = after;
        try {
            opMode.runOpMode();
        } catch (InterruptedException e) {
            throw new AssertionError(e);
        } finally {
            presses(opMode, "stopRequested");
            if (world != null && world.opMode == opMode) world.it.end();
        }
    }

    private static void write(File file, String text) throws IOException {
        try (PrintWriter out = new PrintWriter(file, "UTF-8")) {
            out.print(text);
        }
    }

    // ---- Robot Setup ------------------------------------------------------------------------------------------------

    /** Presses INIT for the program that describes the robot, reads the Driver Station, and presses STOP. */
    private String describes(Runnable blocks) {
        List<String> screen = new ArrayList<>();
        opMode = new BlocksOpMode(blocks);
        opMode.telemetry = (Telemetry) Proxy.newProxyInstance(BlocksTest.class.getClassLoader(), new Class<?>[] {Telemetry.class},
                (proxy, method, args) -> {
                    if (method.getName().equals("addLine")) screen.add(args == null ? "" : (String) args[0]);
                    if (method.getName().equals("update")) presses(opMode, "stopRequested");
                    return method.getReturnType() == boolean.class ? false : null;
                });
        blocks.run();
        return String.join("\n", screen);
    }

    /** The robot of most tests. */
    private void wheels() {
        MyRobot.motors(opMode, "fl", "fr", "bl", "br");
        MyRobot.pinpoint(opMode, "pinpoint", GoBildaOdometryPods.goBILDA_4_BAR_POD);
    }

    private void isDescribed() {
        String says = describes(() -> {
            wheels();
            MyRobot.launcher(opMode, "flywheel", 28);
            MyRobot.lift(opMode, "Slide, slide2");
            MyRobot.arm(opMode, "elbow");
            MyRobot.size(opMode, 16, 15);
            MyRobot.save(opMode);
        });
        assertTrue(says, says.startsWith("YOUR ROBOT IS SAVED"));
    }

    @Test
    public void allProgramsKnowTheRobot() {
        String says = describes(() -> {
            MyRobot.maxAcceleration(opMode, 120);
            MyRobot.odometryAt(opMode, 1, -2);
            wheels();
            MyRobot.size(opMode, 16, 15);
            MyRobot.launcher(opMode, " flywheel ", 28);
            MyRobot.lift(opMode, "slide, slide2");
            MyRobot.turret(opMode, "turn\ttable\\");
            MyRobot.webcam(opMode, "Webcam 1", 7, -1, 9, 180, 20);
            MyRobot.responsiveness(opMode, 0.7);
            MyRobot.noCableCheck(opMode);
            MyRobot.save(opMode);
        });
        assertTrue(says, says.contains("NEXT: press STOP. Then run \"Lodestar 5: Tune Mechanisms\" for flywheel, slide and turn\ttable\\."));
        BlocksRobot robot = BlocksRobot.saved();
        assertEquals("Robot Setup", robot.program());
        assertEquals(120, robot.tuning().maxAcceleration, 0);
        assertEquals(0.7, robot.tuning().responsiveness, 0);
        assertEquals(16, robot.length(), 0);
        assertEquals(15, robot.width(), 0);
        List<String> names = new ArrayList<>();
        for (Mechanism m : robot.mechanisms()) names.add(m.name());
        assertEquals(Arrays.asList("flywheel", "slide", "turn\ttable\\"), names);
        robot.connect(hardware);
        assertEquals(1, robot.drive.cameras().size());
        assertEquals("Pinpoint", robot.odometryKind());
        robot.close();
    }

    /** The web pages of Lodestar are there, unless the team does not want them. */
    @Test
    public void showsItsPagesUnlessTheTeamSaysNo() {
        for (boolean without : new boolean[] {false, true}) {
            describes(() -> {
                wheels();
                if (without) MyRobot.noDashboard(opMode);
                MyRobot.save(opMode);
            });
            assertEquals(!without, BlocksRobot.saved().hasDashboard());
        }
    }

    /** The other ways to find out where the robot is, and an own size of the odometry wheels, which may come later. */
    @Test
    public void knowsEachKindOfOdometry() {
        String[] kinds = {"OTOS", "two wheels", "three wheels", "drive encoders"};
        for (int i = 0; i < kinds.length; i++) {
            int which = i;
            String says = describes(() -> {
                MyRobot.motors(opMode, "fl", "fr", "bl", "br");
                if (which == 0) MyRobot.otos(opMode, "sensor_otos");
                else if (which == 1) MyRobot.twoWheels(opMode, "left", "strafe", GoBildaOdometryPods.goBILDA_SWINGARM_POD);
                else if (which == 2) MyRobot.threeWheels(opMode, "left", "right", "strafe", GoBildaOdometryPods.goBILDA_4_BAR_POD);
                else MyRobot.driveEncoders(opMode);
                MyRobot.odometryAt(opMode, 0, 0);
                MyRobot.otherWheels(opMode, 2, 8192);
                MyRobot.save(opMode);
            });
            assertTrue(says, says.startsWith("YOUR ROBOT IS SAVED"));
            assertEquals(kinds[i], BlocksRobot.saved().odometryKind());
        }
    }

    /** Many starter kits have plain wheels, with one motor or two on each side. */
    @Test
    public void knowsPlainWheels() {
        for (int motors = 2; motors <= 4; motors += 2) {
            boolean two = motors == 2;
            String says = describes(() -> {
                MyRobot.axleAt(opMode, -5.5);
                MyRobot.tank(opMode, two ? "fl" : "fl, bl", two ? "fr" : " fr,br");
                MyRobot.driveEncoders(opMode);
                MyRobot.save(opMode);
            });
            assertTrue(says, says.startsWith("YOUR ROBOT IS SAVED"));
            BlocksRobot robot = BlocksRobot.saved();
            assertTrue(robot.hasPlainWheels());
            assertEquals(-5.5, robot.turnsAround(), 0);
            assertArrayEquals(two ? new String[] {"fl", "fr", "fl", "fr"} : new String[] {"fl", "fr", "bl", "br"}, robot.motorNamesInCode());
        }
    }

    @Test
    public void refusesPlainWheelsThatCannotBe() {
        String[][] wrong = {{"fl, bl", "fr"}, {"one, two, three", "four, five, six"}};
        for (String[] sides : wrong) {
            String says = describes(() -> {
                MyRobot.tank(opMode, sides[0], sides[1]);
                MyRobot.driveEncoders(opMode);
                MyRobot.save(opMode);
            });
            assertEquals("YOUR ROBOT IS NOT SAVED YET\n\nIn the block lodestar.MyRobot.tank, write one motor for each side, or two for each side with a"
                    + " comma in between.", says);
        }
        String says = describes(() -> {
            wheels();
            MyRobot.axleAt(opMode, 3);
            MyRobot.save(opMode);
        });
        assertEquals("YOUR ROBOT IS NOT SAVED YET\n\nlodestar.MyRobot.axleAt is only for a robot with plain wheels instead of mecanum wheels. Such a"
                + " robot has lodestar.MyRobot.tank instead of lodestar.MyRobot.motors in your program \"Robot Setup\".", says);
        assertFalse(BlocksRobot.isSaved());
    }

    /** A tape measure knows better than the wheel's data sheet. */
    @Test
    public void correctsTheDistance() {
        describes(() -> {
            MyRobot.correctDistance(opMode, 48, 47.4);
            wheels();
            MyRobot.save(opMode);
        });
        double usual = OdometryPod.GOBILDA_4_BAR.ticksPerInch;
        assertEquals(usual * 47.4 / 48, BlocksRobot.saved().wheels("goBILDA_4_BAR_POD").ticksPerInch, 1e-9);
    }

    /** With a 0 in the wrong place, the robot would work out nonsense. */
    @Test
    public void refusesNumbersThatCannotBe() {
        Runnable[] wrong = {
            () -> MyRobot.size(opMode, 0, 16),
            () -> MyRobot.launcher(opMode, "flywheel", 0),
            () -> MyRobot.otherWheels(opMode, 0, 8192),
            () -> MyRobot.correctDistance(opMode, 48, -1),
            () -> MyRobot.maxAcceleration(opMode, 0),
            () -> MyRobot.responsiveness(opMode, 0),
        };
        for (Runnable block : wrong) {
            String says = describes(() -> {
                wheels();
                block.run();
                MyRobot.save(opMode);
            });
            assertTrue(says, says.startsWith("YOUR ROBOT IS NOT SAVED YET\n\nEach number in the block lodestar.MyRobot."));
        }
        assertFalse(BlocksRobot.isSaved());
    }

    @Test
    public void saysWhatIsMissing() {
        String says = describes(() -> MyRobot.save(opMode));
        assertTrue(says, says.startsWith("YOUR ROBOT IS NOT SAVED YET") && says.contains("lodestar.MyRobot.motors"));
        says = describes(() -> {
            MyRobot.motors(opMode, "fl", "fr", "bl", "br");
            MyRobot.save(opMode);
        });
        assertTrue(says, says.startsWith("YOUR ROBOT IS NOT SAVED YET") && says.contains("lodestar.MyRobot.pinpoint"));
        assertFalse(BlocksRobot.isSaved());
        IllegalStateException e = assertThrows(IllegalStateException.class, () -> run(1, 1, () -> Auto.startAt(opMode, 0, 0, 0, false)));
        assertTrue(e.getMessage(), e.getMessage().contains("lodestar.MyRobot.save"));
    }

    /** What the program has said before stays, if somebody makes a mistake when they change it. */
    @Test
    public void saysWhichNamesAreWrong() {
        isDescribed();
        found = (RobotHardware) Proxy.newProxyInstance(BlocksTest.class.getClassLoader(), new Class<?>[] {RobotHardware.class},
                (proxy, method, args) -> {
                    if (method.getName().equals("motor") && args[0].equals("lfit")) {
                        throw new MissingDevices("motor", "lfit", Arrays.asList("fl", "fr", "bl", "br", "lift"), null);
                    }
                    try {
                        return method.invoke(hardware, args);
                    } catch (InvocationTargetException e) {
                        throw e.getCause();
                    }
                });
        String says = describes(() -> {
            wheels();
            MyRobot.lift(opMode, "lfit");
            MyRobot.save(opMode);
        });
        assertEquals("YOUR ROBOT IS NOT SAVED YET\n\nThere is no motor called \"lfit\" in the robot configuration. Its motors: fl, fr, bl, br, lift."
                + " Fix it in your program \"Robot Setup\", or in Configure Robot on the Driver Station.", says);
        assertEquals(3, BlocksRobot.saved().mechanisms().size());
    }

    /** Everybody who changes "Robot Setup" has to press INIT for it once more. */
    @Test
    public void noticesThatTheDescriptionIsOld() throws IOException {
        File code = new File(hub.getRoot(), "Robot Setup.js");
        write(code, "one");
        isDescribed();
        run(0.5, 0.5, () -> Auto.startAt(opMode, 0, 0, 0, false));
        assertTrue(world.robot.problems().toString(), world.robot.problems().isEmpty());
        write(code, "two");
        run(0.5, 0.5, () -> Auto.startAt(opMode, 0, 0, 0, false));
        assertTrue(world.robot.problems().toString(), world.robot.problems().toString().contains("You have changed \"Robot Setup\""));
        isDescribed();
        run(0.5, 0.5, () -> Auto.startAt(opMode, 0, 0, 0, false));
        assertTrue(world.robot.problems().toString(), world.robot.problems().isEmpty());
    }

    // ---- Auto and MyPath ---------------------------------------------------------------------------------------------

    /** The same program drives for red and for blue. */
    @Test
    public void drivesForBothAlliances() {
        isDescribed();
        for (boolean blue : new boolean[] {false, true}) {
            robot(blue ? 5 : 4);
            Pose start = Pose.of(-60, -20, 0), end = Pose.of(-20, -40, 90);
            hardware.place(blue ? turned(start) : start);
            List<Pose> readings = new ArrayList<>();
            run(2, 20, () -> {
                Auto.startAt(opMode, -60, -20, 0, blue);
                Auto.waitForStart(opMode);
                Auto.driveTo(opMode, -30, -20, 0, true);
                Auto.waitSeconds(opMode, 0.3);
                MyPath.lineTo(opMode, -30, -50, 0);
                MyPath.maxSpeed(opMode, 30);
                MyPath.curveTo(opMode, -20, -60, -20, -40, 90);
                MyPath.drive(opMode, true);
                readings.add(Pose.of(Place.x(opMode), Place.y(opMode), Place.heading(opMode)));
                assertEquals(20, Place.distanceTo(opMode, -20, -20), 0.5);
                assertTrue(Place.isKnown(opMode));
                assertTrue(Place.status(opMode), Place.status(opMode).startsWith("x "));
                Auto.turnTo(opMode, 180, true);
                assertEquals(180, Math.abs(Place.heading(opMode)), 1.5);
                Auto.face(opMode, -20, 0, true);
                assertEquals(90, Place.heading(opMode), 2.5);
                Auto.stop(opMode);
            });
            assertTrue(fastest + " in/s before START", fastest < 0.5);
            assertEquals(0, readings.get(0).distanceTo(end), 0.3);
            assertEquals(90, readings.get(0).headingDegrees(), 1.5);
            assertEquals(0, hardware.truePose().distanceTo(blue ? turned(end) : end), 0.7);
            assertTrue(world.robot.problems().toString(), world.robot.problems().isEmpty());
        }
    }

    /** Around the HIVE, to the other launching place. */
    @Test
    public void findsItsWayForBothAlliances() {
        isDescribed();
        for (boolean blue : new boolean[] {false, true}) {
            robot(blue ? 5 : 4);
            Pose start = Pose.of(44, -12.75, 180), end = Pose.of(-44, -12.75, 0);
            hardware.place(blue ? turned(start) : start);
            double[] left = {0};
            run(2, 20, () -> {
                Auto.startAt(opMode, 44, -12.75, 180, blue);
                Auto.waitForStart(opMode);
                Auto.findWayTo(opMode, -44, -12.75, 0, false);
                assertTrue(Auto.isDriving(opMode));
                left[0] = Auto.inchesLeft(opMode);
                Auto.waitUntilThere(opMode);
                assertEquals(0, Place.distanceTo(opMode, -44, -12.75), 0.5);
                Auto.findWayTo(opMode, 44, -12.75, 180, true);
                assertEquals(0, Place.distanceTo(opMode, 44, -12.75), 0.5);
                Auto.findWayTo(opMode, 0, -20, 0, true); // it stays where it is
            });
            assertEquals("inches left", 110, left[0], 10);
            assertEquals(0, hardware.truePose().distanceTo(blue ? turned(start) : start), 0.7);
            String problems = world.robot.problems().toString();
            assertTrue(problems, problems.contains("is in the HIVE frame. So findWayTo(...) doesn't go there."));
        }
    }

    /** The same place as seen by the other alliance. */
    private static Pose turned(Pose red) {
        return Pose.of(-red.x, -red.y, red.headingDegrees() + 180);
    }

    /** A path has no stops, and the robot can look along it. */
    @Test
    public void drivesThroughWithoutStopping() {
        isDescribed();
        hardware.place(Pose.of(-60, -20, 0));
        double[] slowest = {Double.MAX_VALUE}, most = {0};
        run(2, 20, () -> {
            Auto.startAt(opMode, -60, -20, 0, false);
            Auto.waitForStart(opMode);
            MyPath.lineTo(opMode, -40, -20, 0);
            MyPath.curveTo(opMode, -20, -20, -20, -45, 0);
            MyPath.faceForward(opMode);
            MyPath.lineTo(opMode, -20, -60, -90);
            MyPath.drive(opMode, false);
            Auto.waitUntilInchesLeft(opMode, 45);
            while (Auto.inchesLeft(opMode) > 15) {
                slowest[0] = Math.min(slowest[0], speed());
                Pose now = hardware.truePose();
                if (now.x > -30 && now.y < -23 && now.y > -40) most[0] = Math.max(most[0], Math.abs(along() - now.headingDegrees()));
            }
            assertTrue(Auto.isDriving(opMode));
            Auto.waitUntilThere(opMode);
            assertFalse(Auto.isDriving(opMode));
            assertEquals(0, Auto.inchesLeft(opMode), 0);
        });
        assertEquals(0, hardware.truePose().distanceTo(Pose.of(-20, -60, -90)), 0.4);
        assertTrue(slowest[0] + " in/s", slowest[0] > 15);
        assertTrue(most[0] + " degrees", most[0] > 0 && most[0] < 12);
    }

    // ---- Drawn paths ---------------------------------------------------------------------------------------------------

    /** The autonomous for the audience side, as it is in the download. */
    @Test
    public void drivesDrawnPaths() {
        isDescribed();
        for (boolean blue : new boolean[] {false, true}) {
            robot(blue ? 7 : 6);
            Pose start = Pose.of(61.6, -12.75, 180), end = Pose.of(-35, -57, -90);
            hardware.place(blue ? turned(start) : start);
            List<Pose> stops = new ArrayList<>();
            run(2, 25, () -> {
                Auto.startAtPath(opMode, "toLaunch", blue);
                Auto.waitForStart(opMode);
                for (String path : new String[] {"toLaunch", "to loading", "ToLaunchAgain", "toPark"}) {
                    MyPath.driveDrawn(opMode, path, true);
                    stops.add(blue ? turned(hardware.truePose()) : hardware.truePose());
                }
            });
            assertTrue(world.robot.problems().toString(), world.robot.problems().isEmpty());
            Pose[] expected = {Pose.of(44, -12.75, 180), end, Pose.of(-44, -12.75, 0), end};
            for (int i = 0; i < 4; i++) {
                assertEquals("stop " + i, 0, stops.get(i).distanceTo(expected[i]), 0.6);
                assertEquals("stop " + i, 0, Math.toDegrees(Math.sin(stops.get(i).heading - expected[i].heading)), 2);
            }
        }
    }

    /** Somebody has drawn other paths. A program that asks for one in every round of a loop drives it once. */
    @Test
    public void drivesWhatTheTeamHasDrawn() {
        isDescribed();
        CodeFiles files = new BlocksPaths(new CodeFiles() {});
        assertEquals(BlocksPaths.NAME, files.drawnPaths());
        assertEquals(Arrays.asList(BlocksPaths.NAME), files.files());
        String before = files.read(BlocksPaths.NAME), after = "Path home = Path.from(-60, -20, 0).lineTo(-30, -20).turnTo(90).build();\n"
                + "Path bad = Path.from(0, 0, 0).lineTo(somewhere).build();";
        assertTrue(before, before.contains("Path toLaunch"));
        assertNotNull("somebody else was quicker", files.write(BlocksPaths.NAME, "something else", after));
        assertEquals(before, files.read(BlocksPaths.NAME));
        assertNull(files.write(BlocksPaths.NAME, before, after));
        assertEquals(after, files.read(BlocksPaths.NAME));

        hardware.place(Pose.of(-60, -20, 0));
        run(2, 8, () -> {
            Auto.startAtPath(opMode, "home", false);
            Auto.waitForStart(opMode);
            do {
                MyPath.driveDrawn(opMode, "home", false);
            } while (Auto.isDriving(opMode));
        });
        assertEquals(0, hardware.truePose().distanceTo(Pose.of(-30, -20, 90)), 0.4);
        run(1, 1, () -> {
            fails("You have no path called \"toLaunch\". There is \"home\" and \"bad\". Draw paths at http://192.168.43.1:8888/paths",
                    () -> Auto.startAtPath(opMode, "toLaunch", false));
            fails("Your path \"bad\" can't be driven. In the path maker, line 2: This page cannot tell what somewhere is",
                    () -> Auto.startAtPath(opMode, "bad", false));
        });
    }

    /** What FIRST's editor makes of these blocks. */
    private void editorSaves(String... calls) throws IOException {
        StringBuilder all = new StringBuilder("function runOpMode() {\n");
        for (String call : calls) {
            all.append("  callJava(miscAccess,\n      \"void\",\n      \"callJava\",\n      \"\",\n      ").append(call).append(");\n");
        }
        write(new File(hub.getRoot(), "Robot Setup.js"), all.append("}\n").toString());
    }

    /** Nobody should have to find out in the middle of a match that a name is wrong. */
    @Test
    public void namesThatAreWrongAreNoticedAtInit() throws IOException {
        String linear = "(com.qualcomm.robotcore.eventloop.opmode.LinearOpMode", string = ",java.lang.String";
        String[] right = {"\"lodestar.Auto startAtPath" + linear + string + ",boolean) void\",\n      null,\n      'toLaunch',\n      false",
                "\"lodestar.MyPath driveDrawn" + linear + string + ",boolean) void\",\n      null,\n      'to loading',\n      true",
                "\"lodestar.Mechanisms spin" + linear + string + ",double,boolean) void\",\n      null,\n      'Flywheel',\n      3000,\n      true",
                "\"lodestar.Mechanisms position" + linear + string + ") double\",\n      null,\n      'lift'",
                "\"lodestar.Auto squareUp" + linear + string + ",boolean) void\",\n      null,\n      'front',\n      true",
                "\"lodestar.Auto waitForStart" + linear + ") void\",\n      null"};
        Runnable robot = () -> {
            MyRobot.motors(opMode, "frontLeft", "frontRight", "backLeft", "backRight");
            MyRobot.pinpoint(opMode, "pinpoint", GoBildaOdometryPods.goBILDA_4_BAR_POD);
            MyRobot.launcher(opMode, "flywheel", 28);
            MyRobot.lift(opMode, "Slide");
            MyRobot.save(opMode);
        };
        editorSaves(right);
        assertTrue(describes(robot).startsWith("YOUR ROBOT IS SAVED"));
        run(1, 0.5, () -> Auto.startAt(opMode, 0, 0, 0, false));
        assertEquals("[]", world.robot.problems().toString());

        List<String> all = new ArrayList<>(Arrays.asList(right));
        all.add(right[1].replace("to loading", "toHive"));
        all.add(right[1].replace("to loading", "Bob\\'s path"));
        all.add(right[2].replace("Flywheel", "claw"));
        all.add(right[2].replace("Flywheel", "claw")); // once is enough
        editorSaves(all.toArray(new String[0]));
        describes(robot);
        run(1, 0.5, () -> Auto.startAt(opMode, 0, 0, 0, false));
        List<String> problems = world.robot.problems();
        assertEquals(problems.toString(), 3, problems.size());
        assertTrue(problems.get(0), problems.get(0).startsWith("You have no path called \"toHive\". There is \"toLaunch\", \"toLoading\", "));
        assertTrue(problems.get(1), problems.get(1).startsWith("You have no path called \"Bob's path\". "));
        assertTrue(problems.get(2), problems.get(2).startsWith("Your robot has no mechanism called \"claw\". It has \"flywheel\" and \"Slide\"."));
    }

    /** Where the robot drives to right now, in degrees. */
    private double along() {
        Twist v = hardware.sim.trueVelocity(); // as the robot sees it
        return hardware.truePose().headingDegrees() + Math.toDegrees(Math.atan2(v.vy, v.vx));
    }

    /** While the robot drives, the program goes on, also with blocks that know nothing about Lodestar. */
    @Test
    public void doesSomethingWhileItDrives() {
        isDescribed();
        hardware.place(Pose.of(-60, -20, 0));
        run(2, 20, () -> {
            Auto.startAt(opMode, -60, -20, 0, false);
            Auto.waitForStart(opMode);
            Auto.limitSpeed(opMode, 30);
            Auto.driveTo(opMode, 0, -20, 0, false);
            assertEquals(60, Auto.inchesLeft(opMode), 1);
            pass(1.2); // it sleeps
            assertTrue(Auto.isDriving(opMode));
            double left = Auto.inchesLeft(opMode);
            assertTrue(left + " in", left > 20 && left < 45);
            assertTrue(speed() + " in/s", speed() > 25 && speed() < 32);
            Mechanisms.moveTo(opMode, "slide", 0, false);
            Auto.limitSpeed(opMode, 0);
            pass(0.4);
            assertTrue(speed() + " in/s", speed() > 35);
            Auto.waitUntilThere(opMode);
        });
        assertEquals(0, hardware.truePose().distanceTo(Pose.of(0, -20, 0)), 0.4);
        assertTrue(world.robot.problems().toString(), world.robot.problems().isEmpty());
    }

    /** A program may ask for its path in every round of a loop, as long as a button is pressed. */
    @Test
    public void asksForTheSamePathOverAndOver() {
        isDescribed();
        hardware.place(Pose.of(-60, -20, 0));
        run(2, 4, () -> {
            Auto.startAt(opMode, -60, -20, 0, false);
            Auto.waitForStart(opMode);
            while (opMode.opModeIsActive()) {
                DriverControl.driveWithSticks(opMode, 1);
                MyPath.lineTo(opMode, -40, -20, 0);
                MyPath.curveTo(opMode, -20, -20, -20, -45, -90);
                MyPath.drive(opMode, false);
            }
        });
        assertEquals(0, hardware.truePose().distanceTo(Pose.of(-20, -45, -90)), 0.4);
    }

    @Test
    public void laysASideAgainstTheWall() {
        isDescribed();
        hardware.sim.walls(70.5, 16, 15);
        hardware.place(Pose.of(-20, -55, 90));
        run(2, 10, () -> {
            Auto.startAt(opMode, -20, -53.5, 90, false);
            Auto.waitForStart(opMode);
            IllegalArgumentException e = assertThrows(IllegalArgumentException.class, () -> Auto.squareUp(opMode, "bakc", true));
            assertTrue(e.getMessage(), e.getMessage().contains("front, back, left, right"));
            e = assertThrows(IllegalArgumentException.class, () -> Auto.squareUpInCorner(opMode, "front, back", true));
            assertEquals("In a corner, two sides next to each other touch the walls, such as \"back, left\".", e.getMessage());
            Auto.squareUp(opMode, "Back, left", true);
        });
        assertEquals(hardware.truePose().y, world.robot.pose().y, 0.35);
        assertEquals(90, hardware.truePose().headingDegrees(), 2);
        assertTrue(world.robot.problems().toString(), world.robot.problems().isEmpty());
    }

    /** With plain wheels, only the front and the back can push. */
    @Test
    public void laysItsBackAgainstTheWallWithPlainWheels() {
        String says = describes(() -> {
            MyRobot.tank(opMode, "fl, bl", "fr, br");
            MyRobot.axleAt(opMode, PlainRobot.AXLE);
            MyRobot.pinpoint(opMode, "pinpoint", GoBildaOdometryPods.goBILDA_4_BAR_POD);
            MyRobot.size(opMode, 16, 15);
            MyRobot.save(opMode);
        });
        assertTrue(says, says.startsWith("YOUR ROBOT IS SAVED"));
        hardware = new SimHardware(PlainRobot.config(), 1);
        hardware.saveCalibration(PlainRobot.tunedOnce());
        found = hardware;
        hardware.sim.walls(70.5, 16, 15);
        hardware.place(Pose.of(-20, -55, 90));
        run(2, 10, () -> {
            Auto.startAt(opMode, -20, -53.5, 90, false);
            Auto.waitForStart(opMode);
            IllegalArgumentException e = assertThrows(IllegalArgumentException.class, () -> Auto.squareUp(opMode, "left, right", true));
            assertEquals("With plain wheels, a robot can only push against a wall with its front or its back. Write one of them into"
                    + " lodestar.Auto.squareUp, or both if both are flat: front, back", e.getMessage());
            Auto.squareUp(opMode, "left, back", true);
        });
        assertEquals(hardware.truePose().y, world.robot.pose().y, 0.35);
        assertEquals(90, hardware.truePose().headingDegrees(), 2);
        assertTrue(world.robot.problems().toString(), world.robot.problems().isEmpty());
    }

    // ---- The ready-made programs in download/blocks ----------------------------------------------------------------------

    /** What is in a file of the download. Gradle starts the tests in the folder of the library. */
    private static String readyMade(String program) throws IOException {
        File its = new File("../download/blocks", program + ".blk");
        if (!its.exists()) its = new File("download/blocks", program + ".blk");
        try (Scanner in = new Scanner(its, "UTF-8")) {
            return in.useDelimiter("\\A").next();
        }
    }

    private void does(String saved, Runnable round) {
        try {
            new SavedProgram(saved, opMode, round).run();
        } catch (Exception e) {
            throw new AssertionError(e);
        }
    }

    /** A team writes the names of its motors into Robot Setup and presses INIT. */
    private void isSetUp() throws IOException {
        String its = readyMade("Robot Setup").replace("frontLeft", "fl").replace("frontRight", "fr").replace("backLeft", "bl").replace("backRight", "br");
        String says = describes(() -> does(its, () -> {}));
        assertTrue(says, says.startsWith("YOUR ROBOT IS SAVED"));
    }

    /**
     * The base autonomous for each side drives its paths and parks, for blue, too. Whoever changes the paths for a new season has to look
     * after it.
     */
    @Test
    public void readyMadeAutonomousParksInTime() throws IOException {
        isSetUp();
        for (String program : new String[] {"RED audience side", "RED far side"}) {
            for (boolean blue : new boolean[] {false, true}) {
                String saved = readyMade(program);
                if (blue) saved = saved.replaceFirst("<field name=\"BOOL\">FALSE<", "<field name=\"BOOL\">TRUE<"); // in its first block
                List<String> paths = new ArrayList<>();
                for (Matcher m = Pattern.compile("<field name=\"TEXT\">(.*?)<").matcher(saved); m.find(); ) paths.add(m.group(1));
                Pose start = BlocksPaths.drawn().path(paths.get(0)).start(), end = BlocksPaths.drawn().path(paths.get(paths.size() - 1)).end();
                robot(blue ? 9 : 8);
                hardware.place(blue ? turned(start) : start);
                String its = saved;
                run(2, 30, () -> {
                    does(its, () -> {});
                    assertFalse(program + " takes longer than 30 seconds", opMode.isStopRequested());
                });
                String which = program + (blue ? ", for blue" : "");
                assertTrue(which + ": " + world.robot.problems(), world.robot.problems().isEmpty());
                Pose at = blue ? turned(hardware.truePose()) : hardware.truePose();
                assertEquals(which + " ends at " + at, 0, at.distanceTo(end), 0.6);
                assertEquals(which + " ends at " + at, 0, Math.toDegrees(Math.sin(at.heading - end.heading)), 2);
            }
        }
    }

    /** Driver control after an autonomous. Each button does what the guide says. */
    @Test
    public void readyMadeDriverControlListensToItsButtons() throws IOException {
        isSetUp();
        hardware.place(Pose.of(-40, -57, 90));
        run(2, 1, () -> {
            Auto.startAt(opMode, -40, -57, 90, false);
            Auto.waitForStart(opMode);
        });
        String saved = readyMade("Drive RED");
        List<Pose> places = new ArrayList<>();
        double[] speeds = new double[2];
        run(2, 13, () -> does(saved, () -> {
            double t = hardware.sim.seconds() - world.startsAt;
            Gamepad pad = opMode.gamepad1;
            pad.left_stick_y = t > 0 && t < 0.8 || t > 12 ? -1 : 0; // up
            pad.left_stick_x = t > 2 && t < 3 ? 1 : 0; // to the right
            pad.left_bumper = t > 2 && t < 3;
            pad.y = t > 4 && t < 6;
            pad.x = t > 6 && t < 6.2;
            pad.back = t > 11 && t < 11.2;
            if (t < 0.8) speeds[0] = speed();
            if (t < 3) speeds[1] = speed();
            for (double each : new double[] {1.9, 3.9, 5.9, 10.9}) if (t > each && t < each + LOOP) places.add(hardware.truePose());
        }));
        assertEquals(4, places.size());
        assertTrue("up is away from the driver: " + places, places.get(0).y > -40 && Math.abs(places.get(0).x + 40) < 3);
        assertTrue("the left bumper is slow: " + speeds[1] + " of " + speeds[0], speeds[1] > 8 && speeds[1] < 0.6 * speeds[0]);
        Pose aims = places.get(2);
        double wanted = Math.toDegrees(Math.atan2(-12.75 - aims.y, -aims.x));
        assertEquals("Y points at the HIVE: " + aims, 0, Math.IEEEremainder(aims.headingDegrees() - wanted, 360), 3);
        assertEquals("X drives to the launching spot: " + places.get(3), 0, places.get(3).distanceTo(Pose.of(44, -12.75, 180)), 0.6);
        Pose last = hardware.truePose();
        assertTrue("after BACK, up is where the front points: " + last, last.x < 34 && Math.abs(last.y + 12.75) < 3);
        assertTrue(world.robot.problems().toString(), world.robot.problems().isEmpty());
    }

    // ---- DriverControl -------------------------------------------------------------------------------------------------

    @Test
    public void drivesWithSticks() {
        isDescribed();
        hardware.place(Pose.of(0, -40, 90));
        run(2, 60, () -> {
            DriverControl.getReady(opMode, false);
            Auto.waitForStart(opMode);
            opMode.gamepad1.left_stick_y = -1; // forward
            drivesFor(1, 1);
            assertTrue(speed() + " in/s", speed() > 45);
            assertEquals(90, along(), 5);
            drivesFor(1, 0.3);
            assertTrue(speed() + " in/s", speed() > 10 && speed() < 25);
            opMode.gamepad1.left_stick_y = 0;
            opMode.gamepad1.right_stick_x = 1; // to the right
            drivesFor(0.6, 0.5);
            opMode.gamepad1.right_stick_x = 0;
            drivesFor(1, 1);
            double turned = hardware.truePose().headingDegrees();
            assertTrue(turned + " degrees", turned < 60);
            opMode.gamepad1.left_stick_y = -1;
            drivesFor(0.3, 1);
            assertEquals("up is still away from the driver", 90, along(), 8);
            opMode.gamepad1.left_stick_y = 0;
            drivesFor(1, 1);
            DriverControl.robotCentric(opMode);
            opMode.gamepad1.left_stick_y = 1; // back to where the robot came from
            drivesFor(0.3, 1);
            assertEquals("up is now where the front points", 0, Math.IEEEremainder(along() - turned - 180, 360), 8);
            opMode.gamepad1.left_stick_y = 0;
            drivesFor(1, 1);
            DriverControl.resetForward(opMode);
            assertEquals(90, Place.heading(opMode), 0.5);
        });
        assertTrue(world.robot.problems().toString(), world.robot.problems().isEmpty());
    }

    private void drivesFor(double seconds, double share) {
        for (double end = hardware.sim.seconds() + seconds; hardware.sim.seconds() < end; ) DriverControl.driveWithSticks(opMode, share);
    }

    /** Aiming lasts for as long as the program says so in each round. */
    @Test
    public void aimsWhileTheDriverDrives() {
        isDescribed();
        hardware.place(Pose.of(-60, -60, 0));
        run(2, 20, () -> {
            Auto.startAt(opMode, -60, -60, 0, false);
            Auto.waitForStart(opMode);
            opMode.gamepad1.left_stick_y = -0.6f;
            for (double end = hardware.sim.seconds() + 1.5; hardware.sim.seconds() < end; ) {
                DriverControl.driveWithSticks(opMode, 1);
                DriverControl.aimAt(opMode, 0, -30);
            }
            Pose now = hardware.truePose();
            assertTrue(now.toString(), now.y > -45);
            assertEquals(Math.toDegrees(Math.atan2(-30 - now.y, 0 - now.x)), now.headingDegrees(), 4);
            opMode.gamepad1.left_stick_y = 0;
            opMode.gamepad1.right_stick_x = 1;
            drivesFor(0.5, 1);
            assertTrue(hardware.truePose().toString(), hardware.truePose().headingDegrees() < now.headingDegrees() - 40);
        });
    }

    /** A button has sent the robot somewhere, and it holds its place there. Another button makes it look at something. */
    @Test
    public void aimsWhileItHoldsItsPlace() {
        isDescribed();
        hardware.place(Pose.of(-60, -20, 0));
        run(2, 20, () -> {
            Auto.startAt(opMode, -60, -20, 0, false);
            Auto.waitForStart(opMode);
            Auto.driveTo(opMode, -40, -20, 0, true);
            drivesFor(0.5, 1);
            for (double end = hardware.sim.seconds() + 1.5; hardware.sim.seconds() < end; ) {
                DriverControl.aimAt(opMode, -40, 30);
                DriverControl.driveWithSticks(opMode, 1);
            }
        });
        assertEquals(90, hardware.truePose().headingDegrees(), 2);
        assertEquals(0, hardware.truePose().distanceTo(Pose.of(-40, -20, 0)), 1);
    }

    /** What the autonomous has found out, driver control knows. A button drives somewhere, and the driver can take over at any time. */
    @Test
    public void driverControlGoesOnFromTheAutonomous() {
        isDescribed();
        hardware.place(turned(Pose.of(-60, -20, 0)));
        run(2, 5, () -> {
            Auto.startAt(opMode, -60, -20, 0, true);
            Auto.waitForStart(opMode);
            Auto.driveTo(opMode, -40, -30, 0, true);
        });
        run(2, 20, () -> {
            DriverControl.getReady(opMode, true);
            Auto.waitForStart(opMode);
            assertEquals(-40, Place.x(opMode), 0.4);
            assertEquals(-30, Place.y(opMode), 0.4);
            opMode.gamepad1.left_stick_y = -1;
            drivesFor(0.4, 1);
            assertEquals("away from the blue wall", 0, Math.IEEEremainder(along() + 90, 360), 6);
            opMode.gamepad1.left_stick_y = 0;
            for (int i = 0; i < 400; i++) {
                Auto.driveTo(opMode, -40, -30, 0, false);
                DriverControl.driveWithSticks(opMode, 1);
            }
            assertEquals(0, hardware.truePose().distanceTo(turned(Pose.of(-40, -30, 0))), 0.5);
            opMode.gamepad1.left_stick_y = -1;
            for (int i = 0; i < 50; i++) {
                Auto.driveTo(opMode, -40, -30, 0, false);
                DriverControl.driveWithSticks(opMode, 1);
            }
            assertTrue(speed() + " in/s", speed() > 20);
        });
    }

    // ---- Mechanisms ----------------------------------------------------------------------------------------------------

    @Test
    public void movesMechanisms() {
        isDescribed();
        run(2, 60, () -> {
            DriverControl.getReady(opMode, false);
            Auto.waitForStart(opMode);
            Mechanisms.spin(opMode, "launcher", 2500, true);
            assertTrue(Mechanisms.isReady(opMode, "FLYWHEEL"));
            assertEquals(2500, Mechanisms.rpm(opMode, "flywheel"), 100);
            Mechanisms.moveTo(opMode, "lift", 15, true);
            assertTrue(Mechanisms.isReady(opMode, "slide"));
            assertEquals(15, Mechanisms.position(opMode, "Slide2, slide"), 0.6);
            Mechanisms.moveTo(opMode, "slide", 5, false);
            assertFalse(Mechanisms.isReady(opMode, "slide"));
            while (!Mechanisms.isReady(opMode, "slide"));
            assertEquals(5, Mechanisms.position(opMode, "slide"), 0.6);

            for (int i = 0; i < 60; i++) {
                Mechanisms.byHand(opMode, "slide", 0.4);
                DriverControl.driveWithSticks(opMode, 1);
            }
            double up = Mechanisms.position(opMode, "slide");
            assertTrue(up + " in", up > 6);
            for (int i = 0; i < 100; i++) DriverControl.driveWithSticks(opMode, 1); // nobody holds the button any more
            double rests = Mechanisms.position(opMode, "slide");
            for (int i = 0; i < 100; i++) DriverControl.driveWithSticks(opMode, 1);
            assertEquals(rests, Mechanisms.position(opMode, "slide"), 0.3);
            assertTrue(rests + " in after " + up, rests < up + 4);

            Mechanisms.off(opMode, "flywheel");
            Auto.waitSeconds(opMode, 4);
            assertTrue(Mechanisms.rpm(opMode, "launcher") + " RPM", Mechanisms.rpm(opMode, "launcher") < 1500);
        });
        assertTrue(world.robot.problems().toString(), world.robot.problems().isEmpty());
    }

    /** The two blocks may come before or after the ones that they are about. */
    @Test
    public void servosMayMoveThem() {
        String says = describes(() -> {
            wheels();
            MyRobot.encoder(opMode, "turret", "count");
            MyRobot.arm(opMode, "wrist");
            MyRobot.turret(opMode, "left, right");
            MyRobot.servos(opMode, "wrist");
            MyRobot.servos(opMode, "Left, Right");
            MyRobot.save(opMode);
        });
        assertTrue(says, says.contains("Then run \"Lodestar 5: Tune Mechanisms\" for wrist and left."));
        run(2, 20, () -> {
            DriverControl.getReady(opMode, false);
            Auto.waitForStart(opMode);
            Mechanisms.moveTo(opMode, "wrist", 70, true);
            assertEquals(70, Mechanisms.position(opMode, "arm"), 2);
            Mechanisms.moveTo(opMode, "turret", -40, true);
            assertEquals(-40, Mechanisms.position(opMode, "turret"), 2);
        });
        assertTrue(world.robot.problems().toString(), world.robot.problems().isEmpty());
        assertFalse("it goes there by itself", Double.isNaN(hardware.simServo("wrist").signal()));
        assertTrue("its encoder has counted", Math.abs(hardware.simEncoder("count").ticks()) > 20);
        says = describes(() -> {
            wheels();
            MyRobot.arm(opMode, "wrist");
            MyRobot.servos(opMode, "claw");
            MyRobot.save(opMode);
        });
        assertEquals("YOUR ROBOT IS NOT SAVED YET\n\nThe block lodestar.MyRobot.servos says something about \"claw\", but this robot has no lift, arm or"
                + " turret with that name.", says);
    }

    @Test
    public void saysWhichMechanismsThereAre() {
        isDescribed();
        run(1, 5, () -> {
            DriverControl.getReady(opMode, false);
            fails("no mechanism called \"claw\". It has \"flywheel\", \"Slide\" and \"elbow\". Add it to your program \"Robot Setup\"",
                    () -> Mechanisms.moveTo(opMode, "claw", 1, false));
            fails("lodestar.Mechanisms.spin needs a launcher, and \"elbow\" is something else", () -> Mechanisms.spin(opMode, "elbow", 1, false));
            fails("lodestar.Mechanisms.position needs a lift, an arm or a turret", () -> Mechanisms.position(opMode, "launcher"));
            fails("\"arm\" always holds its place", () -> Mechanisms.off(opMode, "arm"));
        });
    }

    /** Nobody has tuned the lift yet, so it can't go anywhere. The drivers read that before START, and once more when the program moves it. */
    @Test
    public void saysThatTheLiftIsNotTuned() {
        isTuned = false;
        isDescribed();
        run(2, 5, () -> {
            Auto.startAt(opMode, 0, -40, 0, false);
            Set<String> read = new HashSet<>();
            opMode.telemetry = (Telemetry) Proxy.newProxyInstance(BlocksTest.class.getClassLoader(), new Class<?>[] {Telemetry.class},
                    (proxy, method, args) -> {
                        if (method.getName().equals("addData")) read.add(args[0] + ": " + args[1]);
                        return method.getReturnType() == boolean.class ? false : null;
                    });
            Auto.waitForStart(opMode);
            assertEquals(new HashSet<>(Arrays.asList("Slide: NOT SET UP. Run Lodestar 5: Tune Mechanisms",
                    "elbow: NOT SET UP. Run Lodestar 5: Tune Mechanisms")), read);
            Mechanisms.byHand(opMode, "lift", 0.4);
            Auto.waitSeconds(opMode, 0.2);
            assertTrue(world.robot.problems().toString(), world.robot.problems().isEmpty());
            Mechanisms.moveTo(opMode, "lift", 10, true);
            Auto.waitSeconds(opMode, 0.1);
            assertEquals("[Slide can't go to a place yet, because nobody has tuned it. Run \"Lodestar 5: Tune Mechanisms\" once. Until then only"
                    + " the stick moves it.]", world.robot.problems().toString());
        });
    }

    /** Numbers have to be easy to read on the Driver Station. */
    @Test
    public void numbersAreShort() {
        isDescribed();
        hardware.place(Pose.of(-60, -20, 0));
        run(2, 20, () -> {
            Auto.startAt(opMode, -60, -20, 0, false);
            Auto.waitForStart(opMode);
            Mechanisms.spin(opMode, "launcher", 2600, false);
            Auto.driveTo(opMode, -10, 10, 77, false);
            Auto.waitUntilInchesLeft(opMode, 25);
            double[] all = {Place.x(opMode), Place.y(opMode), Place.heading(opMode), Place.distanceTo(opMode, 1, 2), Auto.inchesLeft(opMode),
                    Mechanisms.position(opMode, "lift"), Mechanisms.rpm(opMode, "launcher")};
            for (int i = 0; i < all.length; i++) {
                String text = String.valueOf(all[i]);
                assertTrue(i + ": " + text, text.length() - text.indexOf('.') <= 3);
            }
            assertTrue(all[4] + " in", all[4] > 20 && all[4] <= 25);
            assertEquals(0, all[6] % 1, 0);
        });
    }

    private static void fails(String message, Runnable blocks) {
        RuntimeException e = assertThrows(RuntimeException.class, blocks::run);
        assertTrue(e.getMessage(), e.getMessage().contains(message));
    }

    // ---- Mistakes and the end ----------------------------------------------------------------------------------------------

    @Test
    public void saysThatTheRobotIsNotReady() {
        isDescribed();
        run(1, 5, () -> {
            fails("The robot is not ready for lodestar.Auto.driveTo. Put the block lodestar.Auto.startAt", () -> Auto.driveTo(opMode, 0, 0, 0, true));
            fails("The robot is not ready for lodestar.Place.x.", () -> Place.x(opMode));
            Auto.startAt(opMode, 0, 0, 0, false);
            fails("Put lodestar.MyPath.lineTo or lodestar.MyPath.curveTo before lodestar.MyPath.drive.", () -> MyPath.drive(opMode, true));
            Auto.startAt(opMode, 10, 0, 0, false); // once more changes only the place
            assertEquals(10, Place.x(opMode), 0.01);
        });
    }

    /** Somebody has put the first block behind the one that waits for START. */
    @Test
    public void saysThatItStartsTooLate() {
        isDescribed();
        hardware.place(Pose.of(0, -20, 0));
        run(0, 10, () -> {
            presses(opMode, "isStarted");
            Auto.startAt(opMode, 0, -20, 0, false);
            Auto.driveTo(opMode, 20, -20, 0, true);
        });
        assertEquals(0, hardware.truePose().distanceTo(Pose.of(20, -20, 0)), 0.7);
        assertTrue(world.robot.problems().toString(), world.robot.problems().toString().contains("before the one that waits for START"));
    }

    /** After STOP, each block comes back at once, does nothing, and says 0 or false. */
    @Test
    public void allBlocksEndWithStop() throws ReflectiveOperationException {
        isDescribed();
        hardware.place(Pose.of(-60, -20, 0));
        run(2, 0.5, () -> {
            Auto.startAt(opMode, -60, -20, 0, false);
            Auto.waitForStart(opMode);
            Auto.driveTo(opMode, 0, -20, 0, true);
            assertTrue(opMode.isStopRequested());
        });
        double before = hardware.sim.seconds();
        assertEquals(2.5, before, 0.2);
        for (Class<?> each : BLOCKS) {
            for (Method block : blocksOf(each)) {
                Object[] values = new Object[block.getParameterTypes().length];
                for (int i = 0; i < values.length; i++) values[i] = anything(block.getParameterTypes()[i]);
                Object answer = block.invoke(null, values);
                if (answer instanceof Double) assertEquals(block.getName(), 0, (Double) answer, 0);
                else if (answer instanceof Boolean) assertFalse(block.getName(), (Boolean) answer);
                else if (answer != null) assertEquals(block.getName(), "", answer);
            }
        }
        assertEquals(before, hardware.sim.seconds(), 0);
    }

    private Object anything(Class<?> type) {
        return type == LinearOpMode.class ? opMode : type == double.class ? (Object) 1.0 : type == boolean.class ? (Object) true
                : type == String.class ? "slide" : GoBildaOdometryPods.goBILDA_4_BAR_POD;
    }

    // ---- What FIRST's editor needs --------------------------------------------------------------------------------------------

    private static List<Method> blocksOf(Class<?> all) {
        List<Method> blocks = new ArrayList<>();
        for (Method m : all.getDeclaredMethods()) if (Modifier.isPublic(m.getModifiers())) blocks.add(m);
        return blocks;
    }

    /** The editor leaves out all labels and values of a block if it does not get as many as the block has parameters. */
    @Test
    public void editorShowsEachBlockAsItShould() {
        for (Class<?> each : BLOCKS) {
            assertNotNull(each.getName(), each.getAnnotation(ExportClassToBlocks.class));
            Set<String> names = new HashSet<>();
            for (Method block : blocksOf(each)) {
                String name = each.getSimpleName() + "." + block.getName();
                ExportToBlocks look = block.getAnnotation(ExportToBlocks.class);
                Class<?>[] types = block.getParameterTypes();
                assertNotNull(name, look);
                assertTrue(name + " is there twice", names.add(block.getName()));
                assertTrue(name, Modifier.isStatic(block.getModifiers()));
                assertEquals(name, "call", look.heading());
                assertSame(name, LinearOpMode.class, types[0]);
                assertEquals(name, types.length, look.parameterLabels().length);
                assertEquals(name, types.length, look.parameterDefaultValues().length);
                assertTrue(name, types.length <= 21);
                String about = look.tooltip();
                assertTrue(name + ": " + about, about.endsWith(".") && about.length() < 260 && !about.contains("\"") && !about.contains("'"));
                for (int i = 1; i < types.length; i++) {
                    String value = look.parameterDefaultValues()[i];
                    assertFalse(name, look.parameterLabels()[i].isEmpty());
                    if (types[i] == double.class) Double.parseDouble(value);
                    else if (types[i] == boolean.class) assertTrue(name, value.equals("true") || value.equals("false"));
                    else if (types[i] == GoBildaOdometryPods.class) GoBildaOdometryPods.valueOf(value);
                    else assertTrue(name, types[i] == String.class && !value.isEmpty());
                }
                Class<?> answer = block.getReturnType();
                assertTrue(name, answer == void.class || answer == double.class || answer == boolean.class || answer == String.class);
            }
        }
    }

    /**
     * A program that a team has saved finds its blocks by their names and by the types of what is plugged into them. So none of these may ever
     * change or go away. New ones may be added here.
     */
    @Test
    public void savedProgramsFindTheirBlocks() {
        Set<String> all = new TreeSet<>();
        for (Class<?> each : BLOCKS) {
            for (Method block : blocksOf(each)) {
                StringBuilder types = new StringBuilder();
                Class<?>[] its = block.getParameterTypes();
                for (int i = 1; i < its.length; i++) types.append(i > 1 ? ", " : "").append(its[i].getSimpleName());
                all.add(block.getReturnType().getSimpleName() + " " + each.getName() + "." + block.getName() + "(" + types + ")");
            }
        }
        Set<String> released = new TreeSet<>(Arrays.asList(
                "boolean lodestar.Auto.isDriving()",
                "boolean lodestar.Mechanisms.isReady(String)",
                "boolean lodestar.Place.isKnown()",
                "double lodestar.Auto.inchesLeft()",
                "double lodestar.Mechanisms.position(String)",
                "double lodestar.Mechanisms.rpm(String)",
                "double lodestar.Place.distanceTo(double, double)",
                "double lodestar.Place.heading()",
                "double lodestar.Place.x()",
                "double lodestar.Place.y()",
                "String lodestar.Place.status()",
                "void lodestar.Auto.driveTo(double, double, double, boolean)",
                "void lodestar.Auto.face(double, double, boolean)",
                "void lodestar.Auto.findWayTo(double, double, double, boolean)",
                "void lodestar.Auto.limitSpeed(double)",
                "void lodestar.Auto.squareUp(String, boolean)",
                "void lodestar.Auto.squareUpInCorner(String, boolean)",
                "void lodestar.Auto.startAt(double, double, double, boolean)",
                "void lodestar.Auto.startAtPath(String, boolean)",
                "void lodestar.Auto.stop()",
                "void lodestar.Auto.turnTo(double, boolean)",
                "void lodestar.Auto.waitForStart()",
                "void lodestar.Auto.waitSeconds(double)",
                "void lodestar.Auto.waitUntilInchesLeft(double)",
                "void lodestar.Auto.waitUntilThere()",
                "void lodestar.DriverControl.aimAt(double, double)",
                "void lodestar.DriverControl.driveWithSticks(double)",
                "void lodestar.DriverControl.getReady(boolean)",
                "void lodestar.DriverControl.resetForward()",
                "void lodestar.DriverControl.robotCentric()",
                "void lodestar.Mechanisms.byHand(String, double)",
                "void lodestar.Mechanisms.moveTo(String, double, boolean)",
                "void lodestar.Mechanisms.off(String)",
                "void lodestar.Mechanisms.spin(String, double, boolean)",
                "void lodestar.MyPath.curveTo(double, double, double, double, double)",
                "void lodestar.MyPath.drive(boolean)",
                "void lodestar.MyPath.driveDrawn(String, boolean)",
                "void lodestar.MyPath.faceBackward()",
                "void lodestar.MyPath.faceForward()",
                "void lodestar.MyPath.lineTo(double, double, double)",
                "void lodestar.MyPath.maxSpeed(double)",
                "void lodestar.MyRobot.arm(String)",
                "void lodestar.MyRobot.axleAt(double)",
                "void lodestar.MyRobot.correctDistance(double, double)",
                "void lodestar.MyRobot.driveEncoders()",
                "void lodestar.MyRobot.encoder(String, String)",
                "void lodestar.MyRobot.launcher(String, double)",
                "void lodestar.MyRobot.lift(String)",
                "void lodestar.MyRobot.limelight(String, double, double, double, double, double)",
                "void lodestar.MyRobot.maxAcceleration(double)",
                "void lodestar.MyRobot.motors(String, String, String, String)",
                "void lodestar.MyRobot.noCableCheck()",
                "void lodestar.MyRobot.noDashboard()",
                "void lodestar.MyRobot.odometryAt(double, double)",
                "void lodestar.MyRobot.otherWheels(double, double)",
                "void lodestar.MyRobot.otos(String)",
                "void lodestar.MyRobot.pinpoint(String, GoBildaOdometryPods)",
                "void lodestar.MyRobot.responsiveness(double)",
                "void lodestar.MyRobot.save()",
                "void lodestar.MyRobot.servos(String)",
                "void lodestar.MyRobot.size(double, double)",
                "void lodestar.MyRobot.tank(String, String)",
                "void lodestar.MyRobot.threeWheels(String, String, String, GoBildaOdometryPods)",
                "void lodestar.MyRobot.turret(String)",
                "void lodestar.MyRobot.twoWheels(String, String, GoBildaOdometryPods)",
                "void lodestar.MyRobot.webcam(String, double, double, double, double, double)",
                "void lodestar.Place.set(double, double, double)"));
        released.removeAll(all);
        assertTrue("these are gone: " + released, released.isEmpty());
    }
}
