package io.github.rejatkrishnan.lodestar.season;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.command.Commands;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.PositionMotor;
import io.github.rejatkrishnan.lodestar.mechanism.Roller;
import io.github.rejatkrishnan.lodestar.plan.Traffic;
import io.github.rejatkrishnan.lodestar.season.BiobuzzPlanner.Place;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.sim.SimRobot;
import org.junit.Test;

public class HivesTest {
    private static final class Robot extends LodestarRobot {
        Robot(double tilt) {
            motors("fl", "fr", "bl", "br");
            pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            if (tilt < 90) webcam("camera", CameraMount.at(7, 0, 9).pitchUp(tilt));
            game(new Biobuzz());
            size(18, 18);
            hideDashboard();
        }

        private void has(Flywheel launcher, Roller... rollers) {
            add(launcher);
            for (Roller r : rollers) add(r);
        }
    }

    private static final Pose START = Pose.of(-61.6, -12.75, 0);

    private final SimHardware world = new SimHardware(new SimConfig(), 1);

    private Robot robot(double tilt) {
        return connect(new Robot(tilt));
    }

    private Robot connect(Robot robot) {
        world.saveCalibration(TestRobot.tunedOnce());
        robot.connect(world);
        if (world.field != null) Biobuzz.lean(world.field, false, false);
        world.place(START);
        robot.drive.setPose(START);
        return robot;
    }

    private void go(Robot robot, double seconds) {
        for (int i = 0; i < seconds * 100; i++) {
            robot.loop();
            world.advance(0.010);
        }
    }

    @Test
    public void knowsHowAMatchBegins() {
        Hives hives = Hives.of(robot(90));
        assertTrue(hives.audienceIsOpen(Alliance.RED));
        assertFalse(hives.audienceIsOpen(Alliance.BLUE));
        assertEquals(16.46, hives.opening(Alliance.RED).x, 0.01);
        assertEquals(-12.75, hives.opening(Alliance.RED).y, 0.01);
        assertEquals(-16.46, hives.opening(Alliance.BLUE).x, 0.01);
        assertFalse(hives.tipped(Alliance.RED) || hives.tipped(Alliance.BLUE) || hives.hasSeen(Alliance.RED));
    }

    @Test
    public void aCameraSeesWhichSideIsUp() {
        Robot robot = robot(40);
        Hives hives = Hives.of(robot);
        go(robot, 0.5);
        assertTrue(hives.hasSeen(Alliance.RED));
        assertFalse(hives.tipped(Alliance.RED));
        Biobuzz.lean(world.field, true, false);
        go(robot, 0.5);
        assertTrue(hives.tipped(Alliance.RED));
        assertFalse(hives.tipped(Alliance.BLUE));
        assertEquals(-16.46, hives.opening(Alliance.RED).x, 0.01);
    }

    @Test
    public void whatTheProgramSaysCountsWhileItSwings() {
        Robot robot = robot(40);
        Hives hives = Hives.of(robot);
        go(robot, 0.5);
        hives.leans(Alliance.RED, false);
        go(robot, 1);
        assertTrue("it hasn't had the time to tip", hives.tipped(Alliance.RED));
        go(robot, Hives.SWINGS);
        assertFalse("but it never did", hives.tipped(Alliance.RED));
    }

    @Test
    public void driverControlGoesOnWithWhatAutonomousKnew() {
        Robot auto = robot(90);
        auto.started(true);
        Hives.of(auto).leans(Alliance.BLUE, true);
        go(auto, 0.1);
        auto.close();
        Robot driving = robot(90);
        driving.resume(180);
        assertTrue(Hives.of(driving).tipped(Alliance.BLUE));
        assertFalse(Hives.of(driving).tipped(Alliance.RED));
        driving.close();
        Robot again = robot(90);
        again.started(true);
        assertFalse("a new match", Hives.of(again).tipped(Alliance.BLUE));
    }

    @Test
    public void aWebcamThatSeesTheFloorSeesRobots() {
        world.others.add(SimRobot.parked(-12, -40));
        Robot robot = robot(0);
        go(robot, 0.1);
        assertEquals(1, robot.robotWatchers().size());
        robot.started(false);
        go(robot, 0.1);
        world.place(Pose.of(-60, -40, 0));
        robot.drive.setPose(Pose.of(-60, -40, 0));
        go(robot, 1);
        assertEquals(1, robot.traffic().others().size());
        Traffic.Other o = robot.traffic().others().get(0);
        assertEquals(-12, o.x, 3);
        assertEquals(-40, o.y, 3);
        assertTrue(o.age() < 0.3 && o.radius() > 8);
        assertEquals(1, robot.traffic().soon(0.5).length);
    }

    @Test
    public void aCameraThatLooksUpSeesNone() {
        world.others.add(SimRobot.parked(-20, -12));
        Robot robot = robot(40);
        go(robot, 1);
        assertTrue(robot.robotWatchers().isEmpty());
        assertEquals(0, robot.traffic().soon(0.5).length);
    }

    // ---- What the autonomous finds in Robot.java ------------------------------------------------------------------------

    private static BiobuzzAuto auto(Robot robot) {
        return new BiobuzzAuto(robot, Alliance.RED, START, new BiobuzzAuto.Settings());
    }

    @Test
    public void launchesFromTheNearestShot() {
        Robot robot = new Robot(90);
        robot.has(new Flywheel("launcher").shot(34, 3000).shot(60, 3500), new Roller("intake"));
        assertEquals(16.46 + 34, auto(connect(robot)).place(Place.FIRST_SIDE).x, 0.01);
    }

    /** Where the robot launches, its front points past the opening. The autonomous turns the turret there on its way, and keeps it there. */
    @Test
    public void pointsTheTurretAtTheOpening() {
        Flywheel launcher = new Flywheel("launcher").shot(28, 3000).shot(60, 4000);
        Roller feeder = new Roller("feeder");
        PositionMotor turret = PositionMotor.turret("turret").ticksPerUnit(10).limits(-170, 170);
        LodestarRobot robot = new LodestarRobot() {{
            motors("fl", "fr", "bl", "br");
            pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            game(new Biobuzz().launchesFrom(44, -12.75, 140));
            size(18, 18);
            hideDashboard();
            add(launcher);
            add(new Roller("intake"));
            add(feeder);
            add(turret);
        }};
        world.saveCalibration(TestRobot.tunedOnce());
        robot.connect(world);
        world.place(START);
        while (!robot.loopBeforeStart(true)) world.advance(0.010);
        robot.drive.setPose(START);
        robot.started(true);
        robot.run(new BiobuzzAuto(robot, Alliance.RED, START, new BiobuzzAuto.Settings()));
        int launches = 0, elsewhere = 0;
        double before = 0, follows = 0;
        for (int i = 0; i < 1500; i++) {
            robot.loop();
            world.advance(0.010);
            if (launcher.targetRpm() > 0 && (Math.abs(turret.goal() - 40) > 5 || Math.abs(launcher.targetRpm() - 3000) > 100)) elsewhere++;
            if (feeder.power() == 0) continue;
            if (launches++ == 0) {
                before = turret.goal();
                world.sim.bump(0, 25, 0); // somebody pushes the robot
            }
            if (launches < 50) {
                follows = Math.max(follows, Math.abs(turret.goal() - before));
                continue;
            }
            Pose is = world.truePose();
            double opening = Math.toDegrees(Math.atan2(-12.75 - is.y, Math.copySign(16.46, is.x) - is.x) - is.heading);
            double off = Math.IEEEremainder(world.simMotor("turret").truePosition() / 10 - opening, 360);
            assertEquals("degrees past the middle of the opening", 0, off, 4);
        }
        assertTrue(launches + " loops", launches > 100);
        assertTrue("on its way it gets ready for another place in " + elsewhere + " loops", elsewhere < 5);
        assertTrue("it follows the opening by " + follows + " degrees", follows > 1);
    }

    @Test
    public void onlyDrivesWithoutMechanisms() {
        BiobuzzAuto auto = auto(robot(90));
        assertTrue(auto.status(), auto.status().contains("only drives"));
    }

    @Test
    public void saysWhatIsMissing() {
        Robot twoLaunchers = new Robot(90);
        twoLaunchers.has(new Flywheel("left").shot(30, 3000), new Roller("intake"));
        twoLaunchers.has(new Flywheel("right").shot(30, 3000));
        assertTrue(says(twoLaunchers).contains("BiobuzzRobot"));
    }

    private String says(Robot robot) {
        connect(robot);
        try {
            auto(robot);
            return "nothing";
        } catch (IllegalStateException e) {
            return e.getMessage();
        }
    }

    @Test
    public void doesNotKeepTheRobotsThatItHasAvoided() {
        Robot robot = robot(90);
        robot.started(true);
        robot.run(auto(robot));
        go(robot, 0.5);
        robot.run(Commands.nothing().needs(robot.drive));
        go(robot, 0.1);
        assertTrue(robot.drive.avoided().isEmpty());
    }
}
