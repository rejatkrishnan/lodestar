package io.github.rejatkrishnan.lodestar.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.Drive;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.dashboard.LastRun;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.CodeFiles;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.hardware.Storage;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.PositionMotor;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import java.io.File;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Properties;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** A simulated robot that stands in for a real one, and that a program drives in real time. */
public class LiveWorldTest {
    private static final Pose START = Pose.of(-60, -20, 0);

    private volatile boolean over;

    private static final class Robot extends LodestarRobot {
        final PositionMotor lift = add(PositionMotor.lift("lift"));
        final Flywheel launcher = add(new Flywheel("launcher"));

        Robot(boolean knowsItsLift) {
            this();
            if (knowsItsLift) lift.ticksPerUnit(100);
        }

        Robot() {
            motors("fl", "fr", "bl", "br");
            pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            game(new Biobuzz());
            hideDashboard();
        }
    }

    @Before
    public void restartTheApp() {
        TestRobot.restartApp();
    }

    @After
    public void stop() {
        over = true;
    }

    /** Moves the world as quickly as somebody watches it. */
    private void runs(LiveWorld world) {
        Thread thread = new Thread(() -> {
            while (!over) {
                world.step(0.010);
                try {
                    Thread.sleep(1); // ten times as quick as in real time
                } catch (InterruptedException e) {
                    return;
                }
            }
        }, "world");
        thread.setDaemon(true);
        thread.start();
    }

    private static Robot begins(LiveWorld world, Pose start) {
        Robot robot = new Robot();
        robot.connect(world.hardware());
        world.connected(robot, false);
        robot.drive.setPose(start);
        world.begin(robot);
        while (!robot.loopBeforeStart(true)) world.next();
        return robot;
    }

    /** It also finds the mechanisms of a robot whose code says nothing about them but their names. */
    @Test
    public void drivesATypicalRobotInItsPlace() {
        SimHardware its = SimHardware.like(RobotCalibration.usual(), 3);
        LiveWorld world = new LiveWorld(its);
        runs(world);
        Robot robot = begins(world, START);
        robot.started(false);
        robot.run(robot.drive.goTo(-20, 10, 90).with(robot.launcher.spin(2000)).with(robot.lift.to(6)));
        long until = System.nanoTime() + 10_000_000_000L;
        while (!robot.scheduler().running().isEmpty() && System.nanoTime() < until) {
            robot.loop();
            world.next();
        }
        assertEquals("[]", robot.scheduler().running().toString());
        assertEquals(0, its.truePose().distanceTo(Pose.of(-20, 10, 90)), 0.5);
        assertEquals(90, world.heading(), 1);
        assertEquals(6, robot.lift.position(), 0.5);
        assertTrue("" + robot.launcher.rpm(), robot.launcher.rpm() > 1500);
        assertEquals("[]", robot.problems().toString());
        robot.close();
        world.end();
    }

    /** People put a robot where the program says, also if it says that only in its loop. */
    @Test
    public void standsWhereTheProgramSays() {
        SimHardware its = SimHardware.like(RobotCalibration.usual(), 3);
        LiveWorld world = new LiveWorld(its);
        runs(world);
        Robot robot = begins(world, START);
        world.beforeStart(robot);
        assertEquals(0, its.truePose().distanceTo(START), 0.5);

        robot.drive.setPose(Pose.of(-60, -19, 2)); // so little can be a wheel that slipped
        world.beforeStart(robot);
        assertEquals(0, its.truePose().distanceTo(START), 0.5);

        Pose other = Pose.of(30, 40, -90);
        robot.drive.setPose(other);
        world.beforeStart(robot);
        assertEquals(0, its.truePose().distanceTo(other), 0.5);
        assertEquals(-90, world.heading(), 0.5);
        robot.close();
        world.end();
    }

    /** One that waits for a camera may stand anywhere, but not in the HIVE. */
    @Test
    public void aRobotThatDoesNotKnowItsPlaceStandsInFrontOfItsDriver() {
        SimHardware its = SimHardware.like(RobotCalibration.usual(), 3);
        LodestarRobot robot = new TestRobot(false, true);
        robot.connect(its);
        its.setUp(robot, true);
        its.placeAtItsStart(robot);
        assertTrue(robot.drive.isLost());
        assertEquals(0, its.truePose().distanceTo(Pose.of(48, -36, 0)), 0.01);
    }

    /** A program has to end quickly after STOP. */
    @Test(timeout = 5000)
    public void nobodyWaitsForAWorldThatStandsStill() {
        LiveWorld world = new LiveWorld(new SimHardware(new SimConfig(), 1));
        world.next();
        world.end();
        for (int i = 0; i < 100; i++) world.next();
    }

    /** The team's code sleeps in the middle of a drive. */
    @Test
    public void somebodyElseDrivesWhileTheProgramSleeps() throws InterruptedException {
        SimHardware its = SimHardware.like(RobotCalibration.usual(), 3);
        LiveWorld world = new LiveWorld(its);
        runs(world);
        Robot robot = begins(world, START);
        robot.started(false);
        robot.run(robot.drive.goTo(-20, -20, 0));
        for (int i = 0; i < 3; i++) {
            robot.loop();
            world.next();
        }
        Pose there = Pose.of(-20, -20, 0);
        for (int i = 0; i < 200 && its.truePose().distanceTo(there) > 0.5; i++) Thread.sleep(50);
        assertEquals(0, its.truePose().distanceTo(there), 0.5);
        robot.close();
        world.end();
    }

    // ---- What stays of it ------------------------------------------------------------------------------------

    private static final class Hub implements Storage {
        private final Properties values = new Properties();
        private final RobotCalibration tuning = TestRobot.tunedOnce();
        boolean isUntouched = true;

        @Override
        public RobotCalibration loadCalibration() {
            return tuning;
        }

        @Override
        public void saveCalibration(RobotCalibration calibration) {
            isUntouched = false;
        }

        @Override
        public Properties loadValues() {
            return values;
        }

        @Override
        public void saveValues(Properties newValues) {
            values.clear();
            values.putAll(newValues);
        }

        @Override
        public CodeFiles code() {
            return CODE;
        }

        @Override
        public File uploads() {
            return new File("uploads");
        }
    }

    private static final CodeFiles CODE = new MemoryCode();

    private static final class MemoryCode implements CodeFiles {
        @Override
        public List<String> files() {
            return Collections.emptyList();
        }

        @Override
        public String read(String file) {
            return null;
        }

        @Override
        public String write(String file, String before, String after) {
            return null;
        }

        @Override
        public List<String> mistakes() {
            return Collections.emptyList();
        }
    }

    /** Whoever changes a number on the dashboard means the real robot. */
    @Test
    public void keepsNumbersForTheRealRobot() {
        Hub hub = new Hub();
        hub.values.setProperty("Driving/Grip", "0.7");
        SimHardware its = SimHardware.like(hub.loadCalibration(), 1);
        its.standsInFor = hub;
        assertEquals("0.7", its.loadValues().getProperty("Driving/Grip"));
        Properties changed = new Properties();
        changed.setProperty("Driving/Grip", "0.5");
        its.saveValues(changed);
        assertEquals("0.5", hub.values.getProperty("Driving/Grip"));
        assertSame(CODE, its.code());
        assertEquals("uploads", its.uploads().getName());

        its.saveCalibration(TestRobot.tunedWithOtos());
        assertTrue("the tuning of the real robot", hub.isUntouched);
        assertNull("the logs of the real robot", its.logs());
    }

    /** A real program goes on where the last real one has ended, whatever a simulated robot has done meanwhile. */
    @Test
    public void leavesNoTrace() {
        SimHardware real = new SimHardware(new SimConfig(), 6);
        real.saveCalibration(TestRobot.tunedOnce());
        real.logs = new MemoryLogs(1);
        drives(real, START, Pose.of(-20, 10, 90), 10, false);
        Pose left = Drive.rememberedPose(60);
        String program = LastRun.opMode(), trouble = LastRun.trouble();
        assertNull(trouble);

        SimHardware other = SimHardware.like(TestRobot.tunedOnce(), 7);
        other.remembers = false;
        other.logs = new MemoryLogs(1);
        Robot robot = drives(other, Pose.of(40, 40, -90), Pose.of(20, 50, 180), 3, true);
        assertEquals("it has a log of its own", 1, other.logs.names().size());
        assertEquals(0, left.distanceTo(Drive.rememberedPose(60)), 0);
        assertEquals(program, LastRun.opMode());
        assertNull(LastRun.trouble());
        assertTrue(robot.pose().distanceTo(left) > 30);

        // The simulated robot doesn't take the place of the real one either.
        Robot next = new Robot(true);
        next.connect(other);
        next.resume(60);
        assertTrue(next.drive.localization().isGuess());
        assertFalse(next.pose().distanceTo(left) < 1);

        next = new Robot(true);
        next.connect(real);
        next.resume(60);
        assertEquals(0, left.distanceTo(next.pose()), 0.5);
        assertEquals("the lift is where the last real program has left it", 10, next.lift.position(), 0.5);
    }

    /** One program, without waiting for anything. */
    private static Robot drives(SimHardware hardware, Pose from, Pose to, double lift, boolean hasTrouble) {
        Robot robot = new Robot(true);
        robot.connect(hardware);
        hardware.setUp(robot, false);
        hardware.place(from);
        robot.drive.setPose(from);
        while (!robot.loopBeforeStart(true)) hardware.advance(0.010);
        robot.started(false);
        robot.run(robot.drive.goTo(to));
        robot.run(robot.lift.to(lift));
        for (int i = 0; i < 250; i++) {
            if (hasTrouble && i == 100) hardware.loseOdometry(0.5);
            robot.loop();
            hardware.advance(0.010);
        }
        robot.close();
        return robot;
    }

    /** The field looks as before a match, whatever the last robot has done on it. */
    @Test
    public void theFieldIsAsBeforeTheMatch() {
        SimHardware its = new SimHardware(new SimConfig(), 1);
        LodestarRobot robot = new TestRobot(false, true);
        robot.connect(its);
        its.setUp(robot, false);
        String before = places(its.field);
        Biobuzz.lean(its.field, true, false);
        assertNotEquals(before, places(its.field));
        its.setUp(robot, false);
        assertEquals(before, places(its.field));
    }

    private static String places(SimField field) {
        StringBuilder all = new StringBuilder();
        for (TagMap.Landmark each : field.landmarks()) all.append(Arrays.toString(field.place(each)));
        return all.toString();
    }
}
