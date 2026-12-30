package io.github.rejatkrishnan.lodestar.season;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.Gamepad;
import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Commands;
import io.github.rejatkrishnan.lodestar.control.PathFollower;
import io.github.rejatkrishnan.lodestar.ftc.LodestarTeleOp;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.Positions;
import io.github.rejatkrishnan.lodestar.mechanism.Roller;
import io.github.rejatkrishnan.lodestar.sim.SimBalls;
import io.github.rejatkrishnan.lodestar.sim.SimBiobuzz;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.sim.SimRobot;
import java.util.ArrayList;
import java.util.List;
import java.util.Properties;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.junit.Before;
import org.junit.Test;

/** One button, and the robot drives to the opening of the HIVE that is up, and launches. */
public class TeleportTest {
    private static final double LENGTH = 17, WIDTH = 15;
    private static final Pose FROM = Pose.of(56, 52, -90), RIGHT = Pose.of(43.96, -12.75, 180), LEFT = Pose.of(-43.96, -12.75, 0);

    /** A robot without mechanisms of its own. The simulated game does what they would do. */
    private static class Robot extends LodestarRobot {
        Robot(boolean camera, Biobuzz game) {
            motors("fl", "fr", "bl", "br");
            pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            if (camera) webcam("camera", CameraMount.at(7, 0, 9).pitchUp(-15));
            game(game);
            size(LENGTH, WIDTH);
            noCableCheck();
            noDashboard();
        }
    }

    private static final class Driving extends LodestarTeleOp {
        private final LodestarRobot robot;
        private final Alliance alliance;
        private final BiobuzzRobot mechanisms;
        Teleport teleport;

        Driving(LodestarRobot robot, Alliance alliance, BiobuzzRobot mechanisms) {
            this.robot = use(robot);
            this.alliance = alliance;
            this.mechanisms = mechanisms;
            gamepad1 = new Gamepad();
            gamepad2 = new Gamepad();
        }

        @Override
        protected void bindings() {
            teleport = mechanisms == null ? new Teleport(robot, alliance) : new Teleport(robot, alliance, mechanisms);
            driveWith(gamepad1).driverFacing(alliance.driverFacing());
            when(() -> gamepad1.x).onPress(teleport.safe());
            when(() -> gamepad1.b).onPress(teleport.aggressive());
            when(() -> gamepad1.a).onPress(teleport.back());
            when(() -> gamepad1.left_trigger > 0.5).onPress(teleport.park());
            when(() -> gamepad1.dpad_left).onPress(teleport::leftIsUp);
            when(() -> gamepad1.dpad_right).onPress(teleport::rightIsUp);
            when(() -> gamepad1.dpad_up).whileHeld(teleport.learnsThisPlace());
            when(() -> gamepad1.back).whileHeld(teleport.isInTheCorner());
            when(() -> gamepad1.right_bumper).whileHeld(teleport.collect());
            when(() -> gamepad1.right_trigger > 0.5).whileHeld(teleport.cycles());
            when(() -> gamepad2.dpad_up).onPress(teleport::launchFaster);
            when(() -> gamepad2.dpad_down).onPress(teleport::launchSlower);
        }
    }

    private final SimHardware world = new SimHardware(new SimConfig(), 3);
    private Driving driving;
    private Gamepad pad;
    private LodestarRobot robot;
    private SimBiobuzz game;
    private double began; // when somebody has pressed START

    /** What the driver has felt in the gamepad: "long", or how many short ones it were. */
    private final List<String> felt = new ArrayList<>();

    @Before
    public void freshApp() {
        TestRobot.restartApp();
        felt.clear();
        world.saveCalibration(TestRobot.tunedOnce());
        world.sim.walls(Game.FIELD_WALL, LENGTH, WIDTH);
    }

    /** Driver control has begun, and the robot knows where it is, as after an autonomous. */
    private void start(Alliance alliance, Pose from) {
        game = new SimBiobuzz(world, alliance, LENGTH, WIDTH, 1);
        start(new Robot(false, new Biobuzz()), alliance, game, from);
    }

    private void start(LodestarRobot robot, Alliance alliance, BiobuzzRobot mechanisms, Pose from) {
        this.robot = robot;
        driving = new Driving(robot, alliance, mechanisms);
        pad = driving.gamepad1;
        if (from != null) world.place(from);
        robot.connect(world);
        world.surround(robot);
        driving.prepare();
        for (int i = 0; i < 200; i++) {
            driving.tickBeforeStart();
            world.advance(0.010);
        }
        if (from != null) robot.drive.setPose(from);
        driving.startPressed();
        began = world.sim.seconds();
        drive(0.1);
    }

    private void loop() {
        driving.tick();
        world.advance(0.010);
        if (game != null) game.advance();
        Gamepad.RumbleEffect buzz = pad.rumbleQueue.poll();
        if (buzz != null) felt.add(buzz.steps.get(0).duration > 500 ? "long" : "" + buzz.steps.stream().filter(s -> s.large > 0).count());
    }

    private void drive(double seconds) {
        for (double end = world.sim.seconds() + seconds; world.sim.seconds() < end; ) loop();
    }

    private void pressX() {
        pad.x = true;
        drive(0.05);
        pad.x = false;
    }

    private void pressB() {
        pad.b = true;
        drive(0.05);
        pad.b = false;
    }

    private void pressA() {
        pad.a = true;
        drive(0.05);
        pad.a = false;
    }

    private void pressLeft() {
        pad.dpad_left = true;
        drive(0.05);
        pad.dpad_left = false;
    }

    private void pressRight() {
        pad.dpad_right = true;
        drive(0.05);
        pad.dpad_right = false;
    }

    private void pressLeftTrigger() {
        pad.left_trigger = 1;
        drive(0.05);
        pad.left_trigger = 0;
    }

    /** Until no trip is on any more, or for so many seconds. Returns how many it took. */
    private double trip(double most) {
        double began = world.sim.seconds();
        do loop();
        while (isBusy() && world.sim.seconds() < began + most);
        return world.sim.seconds() - began;
    }

    /** Whether something else than the sticks uses the drivetrain. */
    private boolean isBusy() {
        Command now = robot.scheduler().using(robot.drive);
        return now != null && !(now instanceof io.github.rejatkrishnan.lodestar.Drive.StickDrive);
    }

    private void assertAt(Pose place) {
        Pose is = world.truePose();
        assertEquals("inches from " + place + " at " + is, 0, is.distanceTo(place), 1);
        assertEquals("degrees", 0, is.headingErrorDegrees(place), 2);
    }

    @Test
    public void drivesToTheOpeningThatIsUpAndLaunches() {
        for (Alliance alliance : Alliance.values()) {
            freshApp();
            start(alliance, alliance.pose(FROM));
            pressB();
            double seconds = trip(12);
            assertTrue("it took " + seconds + " s", seconds < 6);
            // A match begins with the opening up that is at the right hand of both drivers.
            assertAt(alliance.pose(RIGHT));
            assertEquals("balls launched", 4, game.launched);
            assertEquals("into the opening that is down", 0, game.wrongSide);
            assertEquals("the driver feels that it is their turn", "[long]", felt.toString());
        }
    }

    @Test
    public void turnsToTheOtherOpeningWhenTheHiveTips() {
        for (Alliance alliance : Alliance.values()) {
            freshApp();
            start(alliance, alliance.pose(FROM));
            pressB();
            drive(1);
            assertEquals("nothing is launched on the way", 0, game.launched);
            pressLeft();
            trip(12);
            assertAt(alliance.pose(LEFT));
            assertEquals("balls launched", 4, game.launched);
            assertEquals("all from the left", 4, game.wrongSide); // the simulated HIVE has not tipped
            pressRight();
            assertEquals(0, driving.teleport.launchPlace().distanceTo(alliance.pose(RIGHT)), 0.1);
        }
    }

    /** Some drivers want to launch with a button of their own. */
    @Test
    public void onlyDrivesIfTheTeamWantsThat() {
        start(Alliance.RED, FROM);
        driving.teleport.onlyDrives();
        pressB();
        trip(12);
        assertAt(RIGHT);
        drive(2);
        assertEquals("balls launched", 0, game.launched);
    }

    /** Somebody stands there and can't be pushed away. Launching from anywhere else would miss. */
    @Test
    public void doesNotLaunchFromAnywhereElse() {
        SimRobot other = SimRobot.parked(RIGHT.x, RIGHT.y).against(LENGTH, WIDTH);
        other.givesWay = 0;
        world.others.add(other);
        start(Alliance.RED, FROM);
        pressB();
        trip(25);
        assertFalse(isBusy());
        assertEquals("balls launched", 0, game.launched);
        assertTrue(driving.teleport.status(), driving.teleport.status().contains("Something is in the way to the launch place."));
        assertEquals("1", felt.get(felt.size() - 1));
    }

    /** Its own balls tip the HIVE. It must not launch any more into the opening that goes down, see rule G417. */
    @Test
    public void takesTheRestToTheOtherOpening() {
        start(Alliance.RED, FROM);
        game.counts = true;
        pressB();
        while (game.launched < 2) loop();
        pressLeft();
        int right = game.launched;
        trip(12);
        assertTrue(right + " balls on the right", right == 2);
        assertAt(LEFT);
        assertEquals("balls launched", 4, game.launched);
    }

    /** Without sensors that count balls, it can't know whether any are left. Then it is the driver's turn. */
    @Test
    public void stopsLaunchingWhenTheHiveTips() {
        start(Alliance.RED, FROM);
        pressB();
        while (game.launched < 2) loop();
        pressLeft();
        trip(12);
        assertAt(RIGHT);
        assertEquals("balls launched", 2, game.launched);
    }

    @Test
    public void aStickTakesOver() {
        start(Alliance.RED, FROM);
        pressB();
        drive(0.6);
        assertTrue(isBusy());
        pad.left_stick_y = -1;
        drive(0.1);
        assertFalse("the driver drives", isBusy());
        double y = world.truePose().y;
        drive(0.8);
        pad.left_stick_y = 0;
        assertTrue("away from the red driver", world.truePose().y > y + 5);
        drive(3);
        assertEquals("nothing is launched", 0, game.launched);
    }

    @Test
    public void goesBackToWhereItCameFrom() {
        start(Alliance.RED, FROM);
        pressA();
        assertFalse("there was no trip yet", isBusy());
        pressX(); // somebody is careful at first
        drive(0.5);
        Pose here = world.truePose();
        assertTrue(here.distanceTo(FROM) > 2);
        pressB(); // and then not any more
        trip(12);
        assertAt(RIGHT);
        pressA();
        trip(12);
        assertAt(FROM);
    }

    /** Whoever has just been careful wants that on the way back, too. */
    @Test
    public void goesBackInTheSameWay() {
        game = new SimBiobuzz(world, Alliance.RED, LENGTH, WIDTH, 1);
        start(new Robot(true, new Biobuzz()), Alliance.RED, game, FROM);
        pressX();
        trip(12);
        pressA();
        double careful = trip(12);
        assertAt(FROM);
        pressB();
        trip(12);
        pressA();
        double fast = trip(12);
        assertAt(FROM);
        assertTrue(careful + " s, then " + fast + " s", fast < careful - 0.4);
    }

    @Test
    public void buzzesWhenItIsTimeToParkAndParks() {
        double usual = 0;
        for (Alliance alliance : Alliance.values()) {
            for (boolean camera : new boolean[] {false, true}) {
                freshApp();
                game = new SimBiobuzz(world, alliance, LENGTH, WIDTH, 1);
                start(new Robot(camera, new Biobuzz()), alliance, game, alliance.pose(FROM));
                while (!driving.teleport.isTimeToPark() && world.sim.seconds() < began + 120) loop();
                double left = began + 120 - world.sim.seconds();
                assertEquals(left, driving.teleport.secondsLeft(), 0.03);
                assertTrue("it says so " + left + " s before the end", left > 4 && left < 9);
                // A robot that sees others is careful, so it needs longer.
                if (camera) assertEquals(3 + 1.5 * (usual - 3), left, 0.6);
                else usual = left;
                drive(0.05);
                assertEquals("the gamepad buzzes", "[4]", felt.toString());
                pressLeftTrigger();
                double seconds = trip(12);
                assertTrue("it is there " + (left - seconds) + " s before the end", seconds < left - 1);
                assertEquals("points for having left and for parking", 8, game.movement());
                assertTrue(driving.teleport.isParked());
                assertEquals("in the nearer half", -24.75, alliance.pose(world.truePose()).x, 1.5);
                assertFalse("no more need to hurry", driving.teleport.isTimeToPark());
            }
        }
    }

    /** The LOADING ZONE has room for two. */
    @Test
    public void parksBesideItsPartner() {
        for (double x : new double[] {-25, -45}) {
            freshApp();
            SimRobot partner = SimRobot.parked(x, -61).against(LENGTH, WIDTH);
            world.others.clear();
            world.others.add(partner);
            start(new Robot(true, new Biobuzz()), Alliance.RED, game, Pose.of(x + 36, -50, 180));
            drive(0.5); // it sees its partner
            pressLeftTrigger();
            trip(12);
            assertTrue(world.truePose() + " beside " + x, driving.teleport.isParked());
            assertEquals("times that it ran into its partner", 0, partner.hits);
            assertTrue(world.truePose().x > -35 != x > -35);
        }
    }

    @Test
    public void aDriverShowsTheLaunchPlace() throws InterruptedException {
        // It faces 3.7 degrees further to the left than the opening, as with a launcher that is mounted like that. So it does on the other side.
        Pose shown = Pose.of(38, -30, 145), other = Pose.of(-38, -30, 42.4);
        start(Alliance.RED, shown);
        pad.dpad_up = true;
        drive(0.5);
        assertEquals("a short press changes nothing", RIGHT.x, driving.teleport.launchPlace().x, 0.1);
        drive(0.7);
        pad.dpad_up = false;
        assertEquals(0, driving.teleport.launchPlace().distanceTo(shown), 0.5);
        assertTrue(driving.teleport.status(), driving.teleport.status().contains("game(new Biobuzz().launchesFrom(38.0, -30.0, 145));"));
        pressLeft();
        pressB();
        trip(12);
        assertAt(other);

        // It is still there when the robot is switched on the next time, for the other alliance, too.
        for (int i = 0; i < 200 && !saved("38.00 -30.00 145.0"); i++) Thread.sleep(10);
        TestRobot.restartApp();
        start(Alliance.BLUE, Alliance.BLUE.pose(FROM));
        assertEquals(0, driving.teleport.launchPlace().distanceTo(Alliance.BLUE.pose(shown)), 0.5);

        // Whoever writes another place into Robot.java later means that one.
        TestRobot.restartApp();
        start(new Robot(false, new Biobuzz().launchesFrom(50, -12.75, 180)), Alliance.RED, game, FROM);
        assertEquals(50, driving.teleport.launchPlace().x, 0.01);
        pressLeft();
        assertEquals(-50, driving.teleport.launchPlace().x, 0.01);
        assertEquals(0, driving.teleport.launchPlace().headingDegrees(), 0.01);
    }

    private boolean saved(String value) {
        Properties all = world.loadValues();
        return all != null && all.containsValue(value);
    }

    /** A driver may show it at either opening, and for either alliance. It is the same place everywhere. */
    @Test
    public void aDriverMayShowItAnywhere() {
        Pose right = Pose.of(38, -30, 145), left = Pose.of(-38, -30, 42.4);
        for (Alliance alliance : Alliance.values()) {
            for (Pose shown : new Pose[] {right, left}) {
                freshApp();
                world.saveValues(new Properties());
                start(alliance, alliance.pose(shown));
                pad.dpad_up = true;
                drive(1.2);
                pad.dpad_up = false;
                assertEquals("[2]", felt.toString());
                for (Pose expected : new Pose[] {left, right}) {
                    if (expected == left) pressLeft();
                    else pressRight();
                    Pose place = driving.teleport.launchPlace();
                    assertEquals(0, place.distanceTo(alliance.pose(expected)), 0.5);
                    assertEquals(0, place.headingErrorDegrees(alliance.pose(expected)), 1);
                }
            }
        }
    }

    /** What stands on the field is not the same on both sides. */
    @Test
    public void theOtherPlaceIsFreeToo() {
        start(new Robot(false, new Biobuzz().launchesFrom(60, -20, 170)), Alliance.RED, new SimBiobuzz(world, Alliance.RED, LENGTH, WIDTH, 1), FROM);
        assertEquals(0, driving.teleport.launchPlace().distanceTo(Pose.of(60, -20, 170)), 0.01);
        pressLeft();
        Pose there = driving.teleport.launchPlace(); // (-60, -20) would be in the FLOWER
        assertTrue("" + there, there.x < 0 && there.distanceTo(Pose.of(-60, -20, 10)) > 5);
        assertEquals("as far from the opening", Math.hypot(60 - 16.46, 7.25), there.distanceTo(Biobuzz.hive(Alliance.RED, false)), 0.1);
    }

    @Test
    public void inSafeModeItTakesAPlaceBesideAnotherRobot() {
        SimRobot other = SimRobot.parked(46, -20).against(LENGTH, WIDTH);
        game = new SimBiobuzz(world, Alliance.RED, LENGTH, WIDTH, 1);
        world.others.add(other);
        start(new Robot(true, new Biobuzz()), Alliance.RED, game, FROM);
        pressX();
        trip(15);
        assertEquals("times that it ran into the other one", 0, other.hits);
        assertEquals("balls launched", 4, game.launched);
        assertEquals("as far from the opening as always", 27.5, world.truePose().distanceTo(Biobuzz.hive(Alliance.RED, true)), 1);
        assertTrue("" + world.truePose(), world.truePose().distanceTo(RIGHT) > 5);
    }

    @Test
    public void withoutAPlaceItSaysWhatToDo() {
        start(new Robot(false, new Biobuzz()), Alliance.RED, new SimBiobuzz(world, Alliance.RED, LENGTH, WIDTH, 1), null);
        pressB();
        drive(0.3);
        assertFalse(isBusy());
        assertTrue(driving.teleport.status(), driving.teleport.status().contains("corner"));
        world.place(Pose.of(-70.67 + WIDTH / 2, -70.67 + LENGTH / 2, 90));
        pad.back = true;
        drive(1.2);
        pad.back = false;
        pressB();
        trip(12);
        assertAt(RIGHT);
    }

    /** The launcher and the intake from Robot.java. The driver may pick up balls until the robot is there. */
    @Test
    public void launchesWithTheMechanismsOfRobotJava() {
        Flywheel launcher = new Flywheel("launcher").ticksPerTurn(28).shot(30, 3000).shot(50, 3500);
        Roller intake = new Roller("intake"), feeder = new Roller("feeder");
        class Full extends Robot {
            Full() {
                super(false, new Biobuzz());
                add(launcher);
                add(intake);
                add(feeder);
            }
        }
        Full full = new Full();
        start(full, Alliance.RED, null, FROM);
        assertEquals("from the nearest shot", 16.46 + 30, driving.teleport.launchPlace().x, 0.01);
        full.run(intake.in());
        full.run(feeder.out());
        pressB();
        boolean fed = false, spun = false;
        for (int i = 0; i < 800 && isBusy(); i++) {
            loop();
            boolean there = world.truePose().distanceTo(driving.teleport.launchPlace()) < 1;
            if (!there) assertTrue("the driver's intake goes on", world.simMotor("intake").trueSpeed() > 0);
            spun |= launcher.ready();
            if (world.simMotor("feeder").trueSpeed() > 0) {
                fed = true;
                assertTrue("it launches where it should", there);
                assertTrue("the launcher is ready", launcher.ready());
            }
        }
        assertTrue("the launcher was ready", spun);
        assertTrue("the feeder pushed the balls in", fed);
        assertFalse(isBusy());
        assertAt(Pose.of(46.46, -12.75, 180));
        assertNull("the driver's commands are over", robot.scheduler().using(feeder));
        drive(1);
        assertEquals("the feeder has stopped", 0, world.simMotor("feeder").trueSpeed(), 1);
    }

    /** On the way it already turns as fast as it has to there. */
    @Test
    public void theLauncherGetsReadyForTheLaunchPlace() {
        Flywheel launcher = new Flywheel("launcher").shot(30, 3000).shot(50, 3500);
        class Launching extends Robot {
            Launching() {
                super(false, new Biobuzz().launchesFrom(16.46 + 40, -12.75, 180));
                add(launcher);
                add(new Roller("intake"));
            }
        }
        start(new Launching(), Alliance.RED, null, FROM);
        pressB();
        int loops = 0;
        for (; isBusy() && world.truePose().distanceTo(driving.teleport.launchPlace()) > 6; loops++) {
            assertEquals(3250, launcher.targetRpm(), 5);
            loop();
        }
        assertTrue("it took " + loops + " loops", loops > 50);
        while (isBusy() && world.simMotor("intake").trueSpeed() <= 0) loop();
        world.sim.bump(-60, 0, 0); // somebody pushes it closer to the opening
        double closest = 40;
        for (int i = 0; i < 50 && isBusy(); i++) {
            loop();
            double inches = robot.drive.distanceTo(Biobuzz.hive(Alliance.RED, true));
            assertEquals(launcher.rpmFor(inches), launcher.targetRpm(), 15);
            closest = Math.min(closest, inches);
        }
        assertTrue("closest " + closest, closest < 39);
    }

    /** Robot.java only has the names of a launcher and an intake. Everything else, the drivers find out on the field. */
    @Test
    public void aDriverFindsOutHowFastTheLauncherHasToTurn() throws InterruptedException {
        class Launching extends Robot {
            Launching() {
                super(false, new Biobuzz());
                add(new Flywheel("launcher"));
                add(new Roller("intake"));
            }
        }
        start(new Launching(), Alliance.RED, null, FROM);
        String status = driving.teleport.status();
        assertTrue(status, status.contains("It launches with 3000 RPM, which is only a guess."));
        assertAt(launchesWith(3000));
        for (int i = 0; i < 3; i++) press2(true);
        assertAt(launchesWith(3150));
        press2(false);
        assertAt(launchesWith(3100));
        status = driving.teleport.status();
        assertTrue(status, status.contains("It launches with 3100 RPM."));
        assertFalse(status, status.contains("guess"));

        // The robot still knows that the next day.
        for (int i = 0; i < 200 && !saved("3100.0"); i++) Thread.sleep(10);
        freshApp();
        start(new Launching(), Alliance.RED, null, FROM);
        assertTrue(driving.teleport.status(), driving.teleport.status().contains("It launches with 3100 RPM."));
    }

    /** One trip. Whenever the intake pushes balls into the launcher, it has to turn as fast as that. Returns where the robot should be. */
    private Pose launchesWith(double rpm) {
        Flywheel launcher = (Flywheel) robot.mechanisms().get(0);
        pressB();
        int fed = 0;
        for (int i = 0; i < 800 && isBusy(); i++) {
            loop();
            if (world.simMotor("intake").trueSpeed() <= 0) continue;
            fed++;
            assertEquals(rpm, launcher.rpm(), 80);
        }
        assertTrue("it has launched", fed > 50);
        return RIGHT;
    }

    private void press2(boolean up) {
        if (up) driving.gamepad2.dpad_up = true;
        else driving.gamepad2.dpad_down = true;
        drive(0.05);
        driving.gamepad2.dpad_up = driving.gamepad2.dpad_down = false;
        drive(0.05);
    }

    @Test
    public void twoLaunchersAreCorrectedTogether() {
        Flywheel top = new Flywheel("top").shot(28, 3000), bottom = new Flywheel("bottom").shot(28, 2000);
        class Two extends Robot implements BiobuzzRobot {
            Two() {
                super(false, new Biobuzz());
                add(top);
                add(bottom);
            }

            @Override
            public Command collect() {
                return Commands.nothing();
            }

            @Override
            public Command getReady(DoubleSupplier inches) {
                return Commands.together(top.trackDistance(inches), bottom.trackDistance(inches));
            }

            @Override
            public Command launch(int balls) {
                return Commands.waitSeconds(1);
            }
        }
        start(new Two(), Alliance.RED, null, FROM);
        press2(true);
        assertEquals(3050, top.rpmFor(28), 0);
        assertEquals(2050, bottom.rpmFor(28), 0);
        String status = driving.teleport.status();
        assertTrue(status, status.contains("It launches with 3050 and 2050 RPM."));
    }

    /** A robot that does it in its own way says so in Robot.java. */
    @Test
    public void aRobotCanHaveItsOwnMechanisms() {
        int[] asked = {-1, 0};
        class Own extends Robot implements BiobuzzRobot {
            Own() {
                super(false, new Biobuzz());
            }

            @Override
            public Command collect() {
                return Commands.nothing();
            }

            @Override
            public Command launch(int balls) {
                return Commands.run(() -> asked[0] = balls);
            }

            @Override
            public int held() {
                return asked[1];
            }
        }
        start(new Own(), Alliance.RED, null, FROM);
        assertTrue(driving.teleport.status(), driving.teleport.status().contains("Balls: 0 in the robot."));
        pressB();
        trip(12);
        assertEquals("it has no balls", -1, asked[0]);
        asked[1] = 3;
        assertTrue(driving.teleport.status(), driving.teleport.status().contains("Balls: 3 in the robot."));
        pressB();
        trip(12);
        assertEquals("balls to launch", 3, asked[0]);
    }

    // ---- Picking up balls -------------------------------------------------------------------------------------

    /** A robot with a launcher and one roller, which collects and also pushes the balls into it. It has a webcam that sees the floor, if it has one. */
    private static class OneRoller extends Robot {
        final Flywheel launcher = add(new Flywheel("launcher").ticksPerTurn(28).shot(28, 3000));
        final Roller intake = add(new Roller("intake"));

        OneRoller(boolean camera) {
            super(camera, new Biobuzz());
            intakeWidth(11);
        }

        boolean collects() {
            return intake.power() > 0;
        }

        /** Whether something pushes balls into the launcher. */
        boolean pushes() {
            return intake.power() > 0;
        }
    }

    /** It has a second roller for that. So the launcher may turn all the time. */
    private static class Collector extends OneRoller {
        final Roller feeder = add(new Roller("feeder"));

        Collector(boolean camera) {
            super(camera);
        }

        @Override
        boolean pushes() {
            return feeder.power() > 0;
        }
    }

    /** Its intake pushes them into the launcher, but only while a gate is open. */
    private static class WithGate extends OneRoller implements BiobuzzRobot {
        final Positions gate = add(new Positions("gate").at("open", 0.2).at("closed", 0.6).startAt("closed"));

        WithGate(boolean camera) {
            super(camera);
        }

        @Override
        public Command collect() {
            return intake.in();
        }

        @Override
        public Command getReady(DoubleSupplier inchesToHive) {
            return launcher.trackDistance(inchesToHive);
        }

        @Override
        public Command launch(int balls) {
            return Commands.sequence(Commands.waitUntil(launcher::ready).timeout(1), gate.to("open"), intake.in().timeout(0.4 * balls))
                    .finallyDo(() -> gate.set("closed"));
        }

        @Override
        boolean pushes() {
            return intake.power() > 0 && gate.position().equals("open");
        }
    }

    /** One of each kind. */
    private static OneRoller ofKind(int kind) {
        return kind == 0 ? new OneRoller(true) : kind == 1 ? new Collector(true) : new WithGate(true);
    }

    private Collector standsBefore(int balls, boolean camera, Pose from) {
        return standsBefore(balls, camera, from, 4.5);
    }

    private Collector standsBefore(int balls, boolean camera, Pose from, double aside) {
        Collector robot = new Collector(camera);
        standsBefore(robot, balls, from, aside);
        return robot;
    }

    /** The robot stands there, and so many POLLEN lie in front of it, so far to its left and to its right. Its intake never loses one. */
    private void standsBefore(OneRoller robot, int balls, Pose from, double aside) {
        start(robot, Alliance.RED, null, from);
        world.scatter(robot);
        world.loose.all.clear();
        world.loose.intake.loses = 0;
        world.loose.intake.tooFast = 1000;
        for (int i = 0; i < balls; i++) {
            Pose at = from.plusLocal(new Pose(28 + 7 * i, i % 2 == 0 ? aside : -aside, 0));
            world.loose.add(Biobuzz.POLLEN, at.x, at.y);
        }
        drive(0.5); // the camera sees them
    }

    /** Holds a button, 1 for the right bumper and 2 for the right trigger, or 0 for none. */
    private void holds(int button) {
        pad.right_bumper = button == 1;
        pad.right_trigger = button == 2 ? 1 : 0;
    }

    /** Goes on until something happens, for so many seconds at most. */
    private void until(double most, BooleanSupplier happens) {
        for (double end = world.sim.seconds() + most; !happens.getAsBoolean(); ) {
            assertTrue("nothing has happened for " + most + " s", world.sim.seconds() < end);
            loop();
        }
    }

    /** It picks up so many with the right bumper, and then nobody holds that any more. */
    private void picksUp(int balls) {
        int before = world.loose.all.size();
        holds(1);
        until(8, () -> robot.ballsInside().size() == balls && world.loose.all.size() == before - balls);
        drive(0.4);
        holds(0);
        drive(0.2);
        felt.clear();
    }

    private static final Pose OPEN = Pose.of(-55, 45, 0);

    @Test
    public void picksUpFourBallsWhileAButtonIsHeld() {
        Collector robot = standsBefore(4, true, OPEN, 2);
        for (int side : new int[] {-1, 1}) world.loose.add(Biobuzz.POLLEN, OPEN.x + 65, OPEN.y + 8 * side); // so far away that it doesn't touch them
        drive(0.5);
        assertEquals("nothing happens before that", 0, world.truePose().distanceTo(OPEN), 0.2);
        assertFalse(robot.collects());
        assertTrue(driving.teleport.status(), driving.teleport.status().contains("Balls: 0 in the robot, 6 seen on the floor."));
        pad.right_bumper = true;
        double seconds = 0;
        for (; !felt.contains("long") && seconds < 10; seconds += 0.010) loop();
        assertTrue("it took " + seconds + " s", seconds < 5);
        assertEquals("the rules allow no more", 4, 6 - world.loose.all.size());
        assertEquals(4, robot.ballsInside().size());
        assertTrue(driving.teleport.status(), driving.teleport.status().contains("Balls: 4 in the robot, 2 seen on the floor."));
        assertEquals("[long]", felt.toString());
        drive(0.5);
        assertFalse("then the driver has it back, although the button is still held", isBusy() || robot.collects());
        // More are not allowed. But the camera may have miscounted, so whoever insists on it gets one more.
        holds(0);
        drive(1);
        holds(1);
        drive(1);
        assertFalse(isBusy() || robot.collects());
        assertEquals("[long, 1]", felt.toString());
        assertTrue(driving.teleport.status(), driving.teleport.status().contains("has 4 balls, and more are not allowed. Press again if it miscounted."));
        holds(0);
        drive(0.1);
        holds(1);
        until(6, () -> felt.size() > 2);
        assertEquals("[long, 1, long]", felt.toString());
        assertEquals(1, world.loose.all.size());
        assertEquals(5, robot.ballsInside().size());
        holds(0);
        drive(4);
        holds(1);
        drive(1);
        assertEquals("a while later, it has to be asked twice again", 1, world.loose.all.size());
        assertEquals("[long, 1, long, 1]", felt.toString());
        // Then it also launches one more.
        holds(0);
        pressX();
        until(12, robot::pushes);
        double began = world.sim.seconds();
        until(3, () -> !robot.pushes());
        assertEquals("seconds for 5 balls", 5 * 0.35, world.sim.seconds() - began, 0.05);
        drive(0.1);
        assertEquals(0, robot.ballsInside().size());
    }

    /** A sensor doesn't miscount. */
    @Test
    public void takesNoMoreThanFourIfItCountsThem() {
        class Counts extends Collector implements BiobuzzRobot {
            Counts() {
                super(true);
            }

            @Override
            public Command collect() {
                return intake.in();
            }

            @Override
            public Command launch(int balls) {
                return feeder.in().timeout(0.35 * balls);
            }

            @Override
            public int held() {
                return 4;
            }
        }
        Counts robot = new Counts();
        standsBefore(robot, 3, OPEN, 2);
        for (int times = 1; times < 4; times++) {
            holds(1);
            drive(0.5);
            assertFalse(isBusy() || robot.collects());
            assertEquals(times, felt.size());
            assertTrue(driving.teleport.status(), driving.teleport.status().endsWith("The robot has 4 balls, and more are not allowed."));
            holds(0);
            drive(0.1);
        }
    }

    /** Whoever lets go of a button still has the balls that are in the robot, no matter what it did before, and which kind of robot it is. */
    @Test
    public void stillKnowsItsBallsWhenTheDriverLetsGo() {
        for (int kind = 0; kind < 3; kind++) {
            freshApp();
            OneRoller robot = ofKind(kind);
            String its = robot.getClass().getSimpleName();
            standsBefore(robot, 2, OPEN, 2);
            for (int i = 0; i < 2; i++) world.loose.add(Biobuzz.POLLEN, OPEN.x + 58 + 7 * i, OPEN.y); // not right behind the others
            holds(2);
            for (int round = 0; round < 2; round++) {
                until(20, () -> robot.ballsInside().size() == 2);
                for (int times = 0; times < 2; times++) {
                    holds(0);
                    drive(0.5);
                    assertEquals(its + ", round " + round, 4 - world.loose.all.size(), robot.ballsInside().size());
                    holds(times == 0 ? 1 : 2);
                    drive(0.1);
                }
                until(20, () -> robot.pushes() && robot.launcher.ready());
                assertEquals("on the floor", 0, world.loose.all.size());
                assertEquals(its + ", round " + round, 4, robot.ballsInside().size());
                until(5, () -> robot.ballsInside().isEmpty());
                for (int i = 0; i < 4; i++) world.loose.add(Biobuzz.POLLEN, 44, 20 + 7 * i + (i < 2 ? 0 : 16));
            }
        }
    }

    /** The driver takes a stick while the robot launches. So the last ones don't fly, and are still in the robot. */
    @Test
    public void hasTheRestWhenTheDriverStopsALaunch() {
        double[] after = {0.05, 0.8, 1.15}; // seconds of the 1.4 that it needs for four
        int[] keeps = {4, 2, 0};
        for (int i = 0; i < after.length; i++) {
            freshApp();
            Collector robot = standsBefore(4, true, OPEN, 2);
            world.simMotor("launcher").timeConstant = 1;
            picksUp(4);
            pressB();
            until(12, robot::pushes);
            for (double t = 0, ball = 0.1; t < after[i]; t += 0.01) {
                loop();
                if (t < ball) continue;
                world.simMotor("launcher").disturb(0.15); // the wheel needs a moment after each ball
                ball += 0.35;
            }
            assertEquals(4, robot.ballsInside().size());
            pad.left_stick_y = 1;
            drive(0.1);
            assertFalse(isBusy() || robot.pushes());
            assertEquals("stopped after " + after[i] + " s", keeps[i], robot.ballsInside().size());
        }
    }

    /** Something else has to happen first: the wheel turns, but the roller doesn't, or it is the other way around. */
    @Test
    public void noBallLeavesBeforeTheLaunchHasBegun() {
        class Waits extends Collector implements BiobuzzRobot {
            final Positions kicker = add(new Positions("kicker").at("down", 0.2).at("up", 0.6).startAt("down"));
            final boolean kicks;

            Waits(boolean kicks) {
                super(true);
                this.kicks = kicks;
            }

            @Override
            public Command collect() {
                return intake.in();
            }

            @Override
            public Command launch(int balls) {
                Command kick = kicker.to("up").then(Commands.waitSeconds(0.2), kicker.to("down"), Commands.waitSeconds(0.15));
                return kicks ? launcher.spinUp(3000).then(kick.repeatedly().timeout(0.35 * balls))
                        : launcher.spin(3000).then(Commands.waitSeconds(3), feeder.in().timeout(0.35 * balls));
            }
        }
        for (int i = 0; i < 4; i++) {
            freshApp();
            boolean kicks = i < 2, hasBegun = i % 2 == 1;
            Waits robot = new Waits(kicks);
            standsBefore(robot, 4, OPEN, 2);
            world.simMotor("launcher").timeConstant = 1.5; // a heavy wheel
            picksUp(4);
            pressB();
            until(12, () -> robot.launcher.targetRpm() > 0);
            if (hasBegun) until(6, () -> kicks ? robot.launcher.ready() : robot.pushes());
            drive(hasBegun ? 0.8 : kicks ? 1 : 2.9);
            assertEquals("the wheel is fast", hasBegun || !kicks, robot.launcher.ready());
            pad.left_stick_y = 1;
            drive(0.1);
            assertEquals((kicks ? "kicker" : "roller") + (hasBegun ? ", two of four are gone" : ", none is gone"), hasBegun ? 2 : 4, robot.ballsInside().size());
        }
    }

    /** This one needs more than twice as long for a ball. Once it has launched all of them, it knows that. */
    @Test
    public void learnsHowLongItNeedsForABall() {
        class Slow extends Collector implements BiobuzzRobot {
            Slow() {
                super(true);
            }

            @Override
            public Command collect() {
                return intake.in();
            }

            @Override
            public Command getReady(DoubleSupplier inchesToHive) {
                return launcher.trackDistance(inchesToHive);
            }

            @Override
            public Command launch(int balls) {
                return Commands.waitUntil(launcher::ready).then(feeder.in().timeout(0.8 * balls));
            }
        }
        Slow robot = new Slow();
        standsBefore(robot, 4, OPEN, 2);
        picksUp(4);
        pressB();
        until(12, robot::pushes);
        until(4, () -> !robot.pushes());
        drive(0.1);
        assertEquals(0, robot.ballsInside().size());
        for (int i = 0; i < 4; i++) world.loose.add(Biobuzz.POLLEN, 44 + (i % 2 == 0 ? 2 : -2), 20 + 7 * i);
        holds(1);
        until(20, () -> robot.ballsInside().size() == 4);
        holds(0);
        pressB();
        until(12, robot::pushes);
        drive(1.8);
        pad.left_stick_y = 1;
        drive(0.1);
        assertEquals("two of them have left it", 2, robot.ballsInside().size());
    }

    /** It has four already, so it launches them, and only then fetches the next one. */
    @Test
    public void launchesFirstIfItIsFull() {
        Collector robot = standsBefore(4, true, OPEN, 2);
        for (int side : new int[] {-1, 1}) world.loose.add(Biobuzz.POLLEN, OPEN.x + 65, OPEN.y + 8 * side);
        drive(0.5);
        picksUp(4);
        assertEquals("[POLLEN, POLLEN]", robot.seenBalls().stream().map(b -> b.kind.name).collect(java.util.stream.Collectors.toList()).toString());
        holds(2);
        until(12, () -> {
            assertFalse("a fifth one", robot.collects());
            return robot.pushes();
        });
        assertTrue("there is nothing to say about it", felt.isEmpty());
        until(5, () -> !robot.pushes());
        until(12, () -> robot.ballsInside().size() == 2);
    }

    /** The driver lets the last ones out again through the intake, because they are too many or somebody else needs them. */
    @Test
    public void knowsWhatGetsOutThroughTheIntake() {
        Collector robot = standsBefore(3, true, OPEN, 2);
        picksUp(3);
        robot.run(robot.intake.out().timeout(0.8));
        drive(0.2);
        assertEquals("the first one needs a moment", 3, robot.ballsInside().size());
        drive(1);
        assertEquals(1, robot.ballsInside().size());
        drive(1);
        assertEquals(1, robot.ballsInside().size());
        robot.run(robot.intake.out().timeout(1.5));
        drive(2);
        assertEquals(0, robot.ballsInside().size());
    }

    /** This intake also pushes the balls into the launcher. If that still turned while the robot collects, each ball would fly away at once. */
    @Test
    public void aLauncherWithoutAFeederStandsStillWhileTheRobotCollects() {
        OneRoller robot = new OneRoller(true);
        standsBefore(robot, 8, OPEN, 4.5);
        world.simMotor("launcher").timeConstant = 1; // most real ones are that heavy
        holds(2);
        int left = 8, launches = 0;
        for (boolean before = false; launches < 2 || before; ) {
            assertTrue("it launched " + launches + " times", world.sim.seconds() - began < 45);
            loop();
            double rpm = world.simMotor("launcher").trueSpeed() / 28 * 60;
            if (world.loose.all.size() < left) assertTrue("a ball gets in while the launcher turns at " + rpm + " RPM", rpm < 300);
            left = world.loose.all.size();
            boolean now = robot.pushes() && rpm > 2000;
            if (now && !before) {
                launches++;
                assertTrue("" + world.truePose(), world.truePose().distanceTo(driving.teleport.launchPlace()) < 1.5);
                assertTrue(robot.launcher.ready());
            }
            before = now;
        }
        // With the button that only collects, too.
        for (int i = 0; i < 3; i++) world.loose.add(Biobuzz.POLLEN, world.truePose().x + (world.truePose().x > 0 ? 25 : -25), 20 + 7 * i);
        robot.run(robot.launcher.spin(3000));
        holds(0);
        drive(2);
        assertTrue(robot.launcher.ready());
        holds(1);
        until(1, () -> {
            loop();
            return robot.collects();
        });
        assertEquals(0, robot.launcher.targetRpm(), 0);
        assertTrue(robot.launcher.rpm() + " RPM", robot.launcher.rpm() < 350);
    }

    /** All others launch sooner if theirs goes on. */
    @Test
    public void aLauncherWithAFeederOrAGateGoesOn() {
        for (int kind = 1; kind < 3; kind++) {
            freshApp();
            OneRoller robot = ofKind(kind);
            standsBefore(robot, 3, OPEN, 4.5);
            robot.run(robot.launcher.spin(3000));
            drive(2);
            holds(1);
            drive(1);
            assertTrue(robot.collects() && robot.launcher.ready());
        }
    }

    /** A team may have found that out by itself. */
    @Test
    public void aTeamMayStopItsLauncherItself() {
        class Stops extends OneRoller implements BiobuzzRobot {
            Stops() {
                super(true);
            }

            @Override
            public Command collect() {
                return intake.in().with(launcher.off());
            }

            @Override
            public Command launch(int balls) {
                return launcher.spinUp(3000).then(intake.in().timeout(0.35 * balls));
            }
        }
        Stops robot = new Stops();
        standsBefore(robot, 4, OPEN, 2);
        holds(2);
        until(20, () -> robot.pushes() && robot.launcher.ready());
        until(5, () -> robot.ballsInside().isEmpty());
        assertEquals(0, world.loose.all.size());
    }

    @Test
    public void letsGoWithTheButton() {
        Collector robot = standsBefore(4, true, OPEN);
        pad.right_bumper = true;
        drive(0.6);
        assertTrue(isBusy() && robot.collects() && robot.drive.velocity().speed() > 3);
        pad.right_bumper = false;
        drive(0.05);
        assertFalse(isBusy() || robot.collects());
        drive(1);
        assertEquals("it stands", 0, robot.drive.velocity().speed(), 0.5);
        assertTrue(felt.isEmpty());
    }

    /** Whoever pushes a stick steers, and the intake goes on. That is what drivers know from other robots. */
    @Test
    public void aStickTakesTheDriveAndNotTheIntake() {
        for (boolean before : new boolean[] {false, true}) {
            freshApp();
            Collector robot = standsBefore(4, true, OPEN);
            pad.left_stick_y = before ? 0.6f : 0;
            drive(0.1);
            pad.right_bumper = true;
            drive(0.5);
            assertEquals("the robot drives by itself", !before, isBusy());
            assertTrue(robot.collects());
            pad.left_stick_y = -0.6f;
            drive(0.5);
            pad.left_stick_y = 0;
            drive(1);
            assertFalse("it doesn't begin again by itself", isBusy());
            assertTrue(robot.collects());
            pad.right_bumper = false;
            drive(0.05);
            assertFalse(robot.collects());
            pad.right_bumper = true;
            drive(0.3);
            assertTrue("it does when somebody presses the button anew", isBusy());
            assertTrue(felt.isEmpty());
        }
    }

    @Test
    public void withoutACameraOnlyTheIntakeRuns() {
        Collector robot = standsBefore(4, false, OPEN);
        pad.right_bumper = true;
        drive(1);
        assertTrue(robot.collects());
        assertFalse(isBusy());
        pad.left_stick_x = 0.6f; // the driver looks along +y, so +x is to the right
        double began = world.truePose().x;
        drive(1.5);
        assertTrue(world.truePose().x > began + 20);
        assertTrue(robot.collects() && felt.isEmpty());
        assertFalse(driving.teleport.status(), driving.teleport.status().contains("Balls"));
        pad.left_stick_x = 0;
        pad.right_bumper = false;
        pad.right_trigger = 1;
        drive(0.2);
        assertFalse(isBusy() || robot.collects());
        assertEquals("[1]", felt.toString());
        assertTrue(driving.teleport.status(), driving.teleport.status().contains("needs a webcam that sees the floor"));
    }

    /** The cable of the webcam comes loose while the robot drives over balls. It must not drive on blindly, and the driver has to know. */
    @Test
    public void handsTheDriveBackWhenTheWebcamFails() {
        Collector robot = standsBefore(3, true, OPEN);
        for (int i = 0; i < 4; i++) world.loose.add(Biobuzz.POLLEN, OPEN.x + 70 + 8 * i, OPEN.y);
        drive(0.5);
        pad.right_bumper = true;
        drive(0.1);
        world.cameras().get(0).sends = false;
        assertTrue(isBusy());
        drive(0.3);
        assertTrue("it still remembers where the balls are", isBusy());
        drive(1.5);
        assertFalse(isBusy());
        assertTrue("the intake goes on", robot.collects());
        assertEquals("[1]", felt.toString());
        assertTrue(driving.teleport.status(), driving.teleport.status().contains("sends no pictures, so you have to drive"));
        drive(0.5); // it brakes
        pad.left_stick_x = 0.6f; // the driver looks along +y, so +x is to the right
        double began = world.truePose().x;
        drive(1);
        assertTrue(world.truePose().x > began + 15);
        pad.left_stick_x = 0;
        assertTrue(robot.collects());

        pad.right_bumper = false;
        drive(0.5);
        pad.right_bumper = true;
        drive(0.5);
        assertTrue("whoever presses again gets the intake, and hears it again", robot.collects() && !isBusy());
        assertEquals("[1, 1]", felt.toString());
        assertTrue(robot.cameraProblem(), robot.cameraProblem().contains("sends no pictures"));

        pad.right_bumper = false;
        world.cameras().get(0).sends = true;
        drive(0.5);
        pad.right_bumper = true;
        drive(0.3);
        assertTrue("the camera is back", isBusy());
        assertEquals(2, felt.size());
    }

    /** The same with the other button. The robot still launches what it has. */
    @Test
    public void launchesTheRestWhenTheWebcamFails() {
        launchesTheRest(3, "[long, long, 1]"); // all three are in, they are launched, and it can't go on
    }

    /** Now it has one ball, and it is on its way to the next one when it gives up. */
    @Test
    public void launchesASingleBallWhenTheWebcamFails() {
        launchesTheRest(1, "[1, long, 1]"); // it can't go on, it has launched the one that it had, and it still can't go on
    }

    private void launchesTheRest(int near, String feels) {
        Collector robot = standsBefore(near, true, OPEN);
        for (int i = 0; i < 3 && near == 1; i++) world.loose.add(Biobuzz.POLLEN, OPEN.x + 78, OPEN.y - 10 + 10 * i);
        drive(0.5);
        pad.right_trigger = 1;
        drive(0.05);
        for (int i = 0; i < 500 && robot.ballsInside().size() < near - 1; i++) loop();
        world.cameras().get(0).sends = false;
        boolean launches = false;
        for (int i = 0; i < 1500 && isBusy(); i++) {
            loop();
            launches |= robot.feeder.power() > 0;
        }
        assertTrue(launches);
        assertFalse(isBusy() || robot.collects());
        assertEquals("nothing is left in the robot", 0, robot.ballsInside().size());
        assertEquals(feels, felt.toString());
        drive(3);
        assertFalse("it doesn't begin again", isBusy() || robot.collects());
        assertEquals(3, felt.size());

        pad.right_trigger = 0;
        drive(0.1);
        pad.right_trigger = 1;
        drive(0.3);
        assertFalse(isBusy() || robot.collects());
        assertEquals("somebody has pressed it again", 4, felt.size());
        assertTrue(driving.teleport.status(), driving.teleport.status().contains("sends no pictures, so you have to drive"));
    }

    /** Safe mode goes on slowly if the only camera that sees the floor has failed. */
    @Test
    public void aSafeTripArrivesWithoutItsWebcam() {
        for (double after : new double[] {0, 0.5, 1.5}) {
            freshApp();
            start(new Robot(true, new Biobuzz()), Alliance.RED, null, FROM);
            pressX();
            drive(after);
            world.cameras().get(world.cameras().size() - 1).sends = false;
            double took = trip(12);
            assertAt(RIGHT);
            assertTrue("it took " + took + " s", took < 8);
            drive(2);
            assertTrue(robot.cameraProblem(), robot.cameraProblem() != null && robot.cameraProblem().contains("sends no pictures"));
        }
    }

    /** Before anybody has said where it is, it can't drive around anything. */
    @Test
    public void withoutAPlaceOnlyTheIntakeRuns() {
        Collector robot = new Collector(true);
        start(robot, Alliance.RED, null, null);
        world.loose.add(Biobuzz.POLLEN, 30, 0);
        pad.right_bumper = true;
        drive(0.5);
        assertTrue(robot.collects());
        assertFalse(isBusy());
        assertEquals("[1]", felt.toString());
        assertTrue(driving.teleport.status(), driving.teleport.status().contains("corner"));
    }

    @Test
    public void withoutAnIntakeItSaysSo() {
        start(new Robot(true, new Biobuzz()), Alliance.RED, null, OPEN);
        for (int button = 0; button < 2; button++) {
            pad.right_bumper = button == 0;
            pad.right_trigger = button;
            drive(0.3);
            assertFalse(isBusy());
            assertEquals(button + 1, felt.size());
            assertTrue(driving.teleport.status(), driving.teleport.status().contains("Put your intake into Robot.java"));
        }
    }

    /** A team may want several things to happen before its intake runs. When the robot has enough balls, that has to stop anyway. */
    @Test
    public void stopsAnIntakeOfAnyKind() {
        class OwnWay extends Collector implements BiobuzzRobot {
            final boolean inSteps;

            OwnWay(boolean inSteps) {
                super(true);
                this.inSteps = inSteps;
            }

            @Override
            public Command collect() {
                if (inSteps) return intake.out().timeout(0.1).then(intake.in());
                Command runs = intake.in();
                return new Command() {
                    @Override
                    protected void start() {
                        startChild(runs);
                    }

                    @Override
                    protected void run() {
                        stepChild(runs);
                    }

                    @Override
                    protected void end(boolean interrupted) {
                        if (interrupted) endChild(runs, true); // otherwise there is something left to do, the team thinks
                    }
                }.needs(intake);
            }

            @Override
            public Command launch(int balls) {
                return feeder.in().timeout(0.35 * balls);
            }
        }
        for (boolean inSteps : new boolean[] {true, false}) {
            freshApp();
            OwnWay robot = new OwnWay(inSteps);
            standsBefore(robot, 4, OPEN, 2);
            holds(1);
            until(8, () -> felt.contains("long"));
            drive(0.5);
            assertEquals(0, robot.intake.power(), 0);
            holds(2);
            until(12, () -> {
                assertEquals("on its way to the HIVE", 0, robot.intake.power(), 0);
                return robot.pushes();
            });
            assertEquals(4, robot.ballsInside().size());
        }
    }

    /** Two launchers are too much to understand, but there is only one roller. */
    @Test
    public void aRobotWithoutAUsualLauncherCollectsToo() {
        class Two extends Robot {
            final Roller belt = add(new Roller("belt"));

            Two() {
                super(true, new Biobuzz());
                add(new Flywheel("left").shot(30, 3000));
                add(new Flywheel("right").shot(30, 3000));
            }
        }
        Two robot = new Two();
        start(robot, Alliance.RED, null, OPEN);
        world.scatter(robot);
        pad.right_trigger = 1;
        for (int i = 0; i < 3000 && !isBusy(); i++) loop();
        for (int i = 0; i < 3000 && robot.belt.power() > 0; i++) loop();
        assertTrue("" + robot.ballsInside(), robot.ballsInside().size() >= 2);
        trip(10);
        assertTrue("it drives to the launch place", world.truePose().distanceTo(driving.teleport.launchPlace()) < 2);
        drive(1);
        assertFalse("and somebody else launches", isBusy());
        assertFalse(robot.ballsInside().isEmpty());
    }

    /** Four balls, four shots, and the next ones, until all of them are gone. */
    @Test
    public void collectsAndLaunchesAgainAndAgain() {
        Collector robot = standsBefore(8, true, OPEN);
        pad.right_trigger = 1;
        int trips = 0, most = 0;
        boolean launches = false;
        for (double seconds = 0; seconds < 40 && (trips < 2 || launches || !world.loose.all.isEmpty()); seconds += 0.010) {
            loop();
            most = Math.max(most, robot.ballsInside().size());
            boolean now = robot.feeder.power() > 0;
            if (now && !launches) {
                assertTrue(robot.launcher.ready());
                assertTrue("" + world.truePose(), world.truePose().distanceTo(driving.teleport.launchPlace()) < 1.5);
                trips++;
            }
            launches = now;
        }
        assertEquals(4, most);
        assertEquals("all of them are gone", 0, world.loose.all.size());
        // On its way to the HIVE, it may push one of the others away. Then it fetches that later.
        assertTrue("times that it has launched: " + trips, trips == 2 || trips == 3);
        while (robot.ballsInside().size() > 0 && !launches) {
            loop();
            launches = robot.feeder.power() > 0;
        }
        for (int i = 0; i < 300 && robot.feeder.power() > 0; i++) loop();
        assertEquals("the robot is empty", 0, robot.ballsInside().size());
        pad.left_stick_y = -0.5f;
        drive(0.1);
        assertFalse("a stick ends all of it", isBusy() || robot.collects());
    }

    /**
     * Nobody can ask every kind of intake whether it runs. But while the robot drives to the HIVE, it doesn't collect. So it only pushes the balls
     * on its way there, and has none of them.
     */
    @Test
    public void countsNoBallsOnItsWayToTheHive() {
        countsNoBallsOnItsWay(true);
    }

    /** The same if the driver first collects, and then lets it launch. */
    @Test
    public void countsNoBallsOnItsWayToTheHiveWithTwoButtons() {
        countsNoBallsOnItsWay(false);
    }

    private void countsNoBallsOnItsWay(boolean withOneButton) {
        boolean[] collects = {false};
        class Own extends Robot implements BiobuzzRobot {
            Own() {
                super(true, new Biobuzz());
                intakeWidth(11);
            }

            @Override
            public Command collect() {
                return belt(collects);
            }

            @Override
            public Command getReady(DoubleSupplier inchesToHive) {
                return new Command() {}.needs("wheel");
            }

            @Override
            public Command launch(int balls) {
                return Commands.waitSeconds(1).needs("wheel", "pusher");
            }
        }
        Own robot = new Own();
        standsBefore(robot, collects);
        holds(withOneButton ? 2 : 1);
        for (int i = 0; i < 800 && (i < 10 || collects[0]); i++) loop();
        assertEquals("all four are in it", 0, world.loose.all.size());
        if (!withOneButton) {
            holds(0);
            pressB();
        }
        SimBalls.Ball ball = null;
        Pose there = null;
        PathFollower follower = robot.drive.follower();
        for (int i = 0; i < 1500 && robot.scheduler().using("pusher") == null; i++) {
            loop();
            assertEquals("balls in the robot", 4, robot.ballsInside().size());
            if (ball != null || follower.mode() != PathFollower.Mode.PATH || robot.drive.velocity().speed() < 15) continue;
            // One turns up right on its way.
            there = follower.path().poseAt((follower.distanceAlongPath() + 34) / follower.path().length());
            ball = world.loose.add(Biobuzz.POLLEN, there.x, there.y);
        }
        assertTrue("it launches", robot.scheduler().using("pusher") != null);
        assertTrue("it has pushed the ball away", Math.hypot(ball.x - there.x, ball.y - there.y) > 5);
    }

    /** Moves balls into the robot for as long as it runs. Lodestar doesn't know such a mechanism. */
    private static Command belt(boolean[] runs) {
        return new Command() {
            @Override
            protected void run() {
                runs[0] = true;
            }

            @Override
            protected void end(boolean interrupted) {
                runs[0] = false;
            }
        }.needs("belt");
    }

    /** Four POLLEN lie in front of a robot that takes them in as long as its own mechanism runs. */
    private void standsBefore(Robot robot, boolean[] runs) {
        start(robot, Alliance.RED, null, OPEN);
        world.loose.intake = new SimBalls.Intake() {
            @Override
            public boolean runs() {
                return runs[0];
            }
        };
        world.loose.intake.loses = 0;
        for (int i = 0; i < 4; i++) world.loose.add(Biobuzz.POLLEN, OPEN.x + 28 + 5 * i, OPEN.y + (i % 2 == 0 ? 2 : -2));
        drive(0.5);
    }

    /** The team has written all of its mechanisms itself, and the same one collects and launches. Nobody can tell when it does what, except here. */
    @Test
    public void countsBallsWithUnknownMechanisms() {
        boolean[] runs = {false};
        class Own extends Robot implements BiobuzzRobot {
            Own() {
                super(true, new Biobuzz());
                intakeWidth(11);
            }

            @Override
            public Command collect() {
                return belt(runs);
            }

            @Override
            public Command launch(int balls) {
                return belt(runs).timeout(0.35 * balls);
            }
        }
        Own robot = new Own();
        standsBefore(robot, runs);
        for (int balls = 2; balls <= 4; balls += 2) {
            int most = balls;
            holds(1);
            until(8, () -> robot.ballsInside().size() == most);
            holds(0);
            drive(0.5);
            assertEquals(balls, robot.ballsInside().size());
        }
        pressB();
        trip(12);
        assertEquals(0, robot.ballsInside().size());
    }

    /** Whichever button launches them, the balls are gone then. */
    @Test
    public void knowsThatItIsEmptyAfterAnyLaunch() {
        for (boolean stillHeld : new boolean[] {false, true}) {
            freshApp();
            Collector robot = standsBefore(3, true, OPEN, 2);
            picksUp(3);
            if (stillHeld) holds(1); // while somebody else launches
            robot.run(robot.feeder.in().timeout(1));
            drive(0.6);
            assertEquals("the launcher doesn't turn yet, so that only moved them inside of the robot", 3, robot.ballsInside().size());
            robot.run(robot.launcher.spin(3000));
            drive(3);
            assertTrue(robot.launcher.ready());
            robot.run(robot.feeder.in().timeout(0.6));
            drive(0.8);
            assertEquals(0, robot.ballsInside().size());
            assertEquals(stillHeld, robot.collects());
        }
    }

    /** Nobody can ask a gate whether balls go through it. But a command that uses it launches them. */
    @Test
    public void knowsThatItIsEmptyAfterALaunchThroughAGate() {
        WithGate robot = new WithGate(true);
        standsBefore(robot, 3, OPEN, 2);
        picksUp(3);
        robot.run(robot.launcher.spin(3000));
        drive(2);
        assertEquals("nothing opens the gate", 3, robot.ballsInside().size());
        robot.run(robot.launch(3));
        drive(1.5);
        assertEquals(0, robot.ballsInside().size());
    }

    /** With a gate and a roller, the roller tells whether the balls go into the launcher. */
    @Test
    public void asksTheRollerIfThereIsOne() {
        class Both extends Collector implements BiobuzzRobot {
            final Positions gate = add(new Positions("gate").at("open", 0.2).at("closed", 0.6).startAt("closed"));

            Both() {
                super(true);
            }

            @Override
            public Command collect() {
                return intake.in();
            }

            @Override
            public Command launch(int balls) {
                return gate.to("open").then(feeder.in().timeout(0.35 * balls)).finallyDo(() -> gate.set("closed"));
            }
        }
        Both robot = new Both();
        standsBefore(robot, 3, OPEN, 2);
        picksUp(3);
        robot.run(robot.launcher.spin(3000));
        drive(2);
        robot.run(robot.gate.to("open").then(Commands.waitSeconds(1), robot.gate.to("closed")));
        drive(2);
        assertEquals("the gate was open, but nothing pushed them", 3, robot.ballsInside().size());
        robot.run(robot.launch(3));
        drive(2);
        assertEquals(0, robot.ballsInside().size());
    }

    /** A robot may not have those of the other alliance (rule G408), and only takes large ones if Robot.java says that it can. */
    @Test
    public void takesOnlyTheRightBalls() {
        class Large extends Collector implements BiobuzzRobot {
            final boolean large;

            Large(boolean large) {
                super(true);
                this.large = large;
            }

            @Override
            public Command collect() {
                return intake.in();
            }

            @Override
            public Command launch(int balls) {
                return feeder.in().timeout(0.3 * balls);
            }

            @Override
            public boolean takesNectar() {
                return large;
            }
        }
        for (Alliance alliance : Alliance.values()) {
            for (boolean large : new boolean[] {false, true}) {
                freshApp();
                Large robot = new Large(large);
                start(robot, alliance, null, OPEN);
                world.scatter(robot);
                world.loose.all.clear();
                world.loose.intake.loses = 0;
                world.loose.add(Biobuzz.RED_NECTAR, -28, 55);
                world.loose.add(Biobuzz.BLUE_NECTAR, -28, 35);
                world.loose.add(Biobuzz.POLLEN, -15, 45);
                drive(0.5);
                pad.right_bumper = true;
                for (int i = 0; i < 500; i++) loop();
                pad.right_bumper = false;
                List<String> left = new ArrayList<>();
                for (SimBalls.Ball b : world.loose.all) left.add(b.kind.name);
                assertEquals(alliance + (large ? " takes NECTAR" : " takes no NECTAR"), !large ? "[RED NECTAR, BLUE NECTAR]"
                        : alliance == Alliance.RED ? "[BLUE NECTAR]" : "[RED NECTAR]", left.toString());
            }
        }
    }

    /** Nobody can know what two launchers do. Driver control works anyway. */
    @Test
    public void withoutALauncherItOnlyDrives() {
        class Two extends Robot {
            Two() {
                super(false, new Biobuzz());
                add(new Flywheel("left").shot(30, 3000));
                add(new Flywheel("right").shot(30, 3000));
            }
        }
        start(new Two(), Alliance.RED, null, FROM);
        pressB();
        trip(12);
        assertAt(RIGHT);
        press2(true);
        assertTrue(driving.teleport.status(), driving.teleport.status().contains("no Flywheel"));
        assertFalse(driving.teleport.status(), driving.teleport.status().contains("RPM"));
    }
}
