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
import io.github.rejatkrishnan.lodestar.ftc.LodestarTeleOp;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.Roller;
import io.github.rejatkrishnan.lodestar.sim.SimBiobuzz;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.sim.SimRobot;
import java.util.ArrayList;
import java.util.List;
import java.util.Properties;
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
        world.furnish(robot);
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
        pressB();
        trip(12);
        assertEquals("it has no balls", -1, asked[0]);
        asked[1] = 3;
        pressB();
        trip(12);
        assertEquals("balls to launch", 3, asked[0]);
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
