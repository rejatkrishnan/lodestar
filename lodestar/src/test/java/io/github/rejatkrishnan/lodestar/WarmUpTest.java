package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.dashboard.LastRun;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.PositionMotor;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.sim.MemoryLogs;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.concurrent.TimeUnit;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

public class WarmUpTest {
    /** The real robot. Its lift has the same name as the one of the robot that warms up. */
    private static final class Robot extends TestRobot {
        final PositionMotor lift = add(PositionMotor.lift("lift").ticksPerUnit(80).limits(0, 25));
        final Flywheel launcher = add(new Flywheel("launcher").ticksPerTurn(28));

        Robot() {
            super(false, false);
        }
    }

    @Before
    @After
    public void restartTheApp() {
        WarmUp.startOver();
        TestRobot.restartApp();
    }

    /** What a program with everything in it leaves in its log. */
    private static String log(SimHardware hardware) {
        Robot robot = new Robot();
        hardware.saveCalibration(TestRobot.tunedOnce());
        hardware.logs = new MemoryLogs(1);
        robot.connect(hardware);
        hardware.matchMechanisms(robot);
        while (!robot.loopBeforeStart(true)) hardware.advance(0.010);
        robot.started(true);
        Pose start = Pose.of(-30, -10, 0);
        hardware.place(start);
        robot.drive.setPose(start);
        robot.run(robot.lift.to(12));
        robot.run(robot.launcher.spin(2500));
        robot.run(robot.drive.follow(Path.from(start).curveTo(0, -10, 0, 20).turnTo(90).build()).then(robot.drive.goTo(-20, 10, 0)));
        for (int i = 0; i < 400; i++) {
            robot.loop();
            hardware.advance(0.010);
        }
        robot.close();
        return hardware.logs.read(hardware.logs.names().get(0));
    }

    private static Thread itsThread() {
        for (Thread each : Thread.getAllStackTraces().keySet()) if (each.getName().equals("Lodestar warm-up") && each.isAlive()) return each;
        return null;
    }

    private static void waitFor(double share) throws InterruptedException {
        for (int i = 0; WarmUp.share() < share; i++) {
            assertTrue("only " + WarmUp.share(), i < 6000);
            TimeUnit.MILLISECONDS.sleep(10);
        }
    }

    /** If this fails, the simulated robot has changed, and the numbers in WarmUp have to be renewed. */
    @Test
    public void itsRobotDoesWhatARealOneDoes() {
        for (int i = 0; i < 9; i++) {
            WarmUp.Stand robot = new WarmUp().drive(i);
            assertTrue(robot.problems().toString(), robot.problems().isEmpty());
            assertEquals(0, robot.pose().distanceTo(robot.hardware().truePose()), 0.6);
            assertTrue("it does not drive", robot.pose().distanceTo(Pose.ZERO) > 6);
            assertEquals(8, robot.lift.position(), 0.5);
            assertEquals(3000, robot.launcher.rpm(), 90);
        }
    }

    @Test
    public void theRealRobotDrivesJustTheSameMeanwhile() throws InterruptedException {
        String alone = log(new SimHardware(new SimConfig(), 5));
        TestRobot.restartApp();
        WarmUp.begin();
        waitFor(0.01);
        String together = log(new SimHardware(new SimConfig(), 5));
        assertTrue("the warm-up was over before the drive was", WarmUp.share() > 0);
        assertEquals(alone, together.replaceAll(" \\| warmed up to \\d+%", ""));
    }

    @Test
    public void nothingThatItDoesIsKept() {
        SimHardware hardware = new SimHardware(new SimConfig(), 6);
        log(hardware);
        Pose left = Drive.rememberedPose(60);
        String program = LastRun.opMode(), trouble = LastRun.trouble();
        for (int i = 0; i < 5; i++) new WarmUp().drive(i);
        assertEquals(0, left.distanceTo(Drive.rememberedPose(60)), 0);
        assertEquals(program, LastRun.opMode());
        assertEquals(trouble, LastRun.trouble());
        Robot next = new Robot();
        next.connect(hardware);
        next.resume(60);
        assertEquals("the lift is where the last program has left it", 12, next.lift.position(), 0.5);
        assertEquals(0, left.distanceTo(next.pose()), 0.5);

        TestRobot.restartApp();
        new WarmUp().drive(0);
        assertNull(Drive.rememberedPose(60));
    }

    @Test
    public void stopsAtStartAndGoesOnBeforeTheNextOne() throws InterruptedException {
        WarmUp.begin();
        waitFor(0.02);
        Thread thread = itsThread();
        WarmUp.end();
        double soFar = WarmUp.share();
        if (thread != null) thread.join(2000);
        assertFalse("still running", thread != null && thread.isAlive());
        assertTrue(soFar < 1);
        assertEquals(soFar, WarmUp.share(), 0);

        WarmUp.begin();
        waitFor(1);
        thread = itsThread();
        if (thread != null) thread.join(2000);
        WarmUp.begin();
        assertNull("there is nothing left to do", itsThread());
    }
}
