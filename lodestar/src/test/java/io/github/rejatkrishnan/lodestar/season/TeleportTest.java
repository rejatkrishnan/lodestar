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
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.PositionMotor;
import io.github.rejatkrishnan.lodestar.mechanism.Positions;
import io.github.rejatkrishnan.lodestar.mechanism.Roller;
import io.github.rejatkrishnan.lodestar.mechanism.Sensor;
import io.github.rejatkrishnan.lodestar.sim.SimBalls;
import io.github.rejatkrishnan.lodestar.sim.SimBiobuzz;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.sim.SimRobot;
import io.github.rejatkrishnan.lodestar.sim.SimSensor;
import java.util.ArrayList;
import java.util.Arrays;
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
        boolean finishes;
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
            when(() -> gamepad1.left_trigger > 0.5).onPress(finishes ? teleport.finish() : teleport.park());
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
    private boolean finishes; // the left trigger launches what is left, and only then parks

    /** What the driver has felt in the gamepad: "long", or how many short ones it were. */
    private final List<String> felt = new ArrayList<>();

    @Before
    public void freshApp() {
        TestRobot.restartApp();
        felt.clear();
        world.others.clear();
        world.saveCalibration(TestRobot.tunedOnce());
        world.sim.walls(Game.FIELD_WALL, LENGTH, WIDTH);
    }

    /** Driver control has begun, and the robot knows where it is, as after an autonomous. */
    private void start(Alliance alliance, Pose from) {
        game = new SimBiobuzz(world, alliance, LENGTH, WIDTH, 1);
        start(new Robot(false, new Biobuzz()), alliance, game, from);
    }

    private void start(LodestarRobot robot, Alliance alliance, BiobuzzRobot mechanisms, Pose from) {
        pressInit(robot, alliance, mechanisms, from);
        if (from != null) robot.drive.setPose(from);
        driving.startPressed();
        began = world.sim.seconds();
        drive(0.1);
    }

    /** It stands there now, but nobody has told it that. */
    private void pressInit(LodestarRobot robot, Alliance alliance, BiobuzzRobot mechanisms, Pose from) {
        this.robot = robot;
        driving = new Driving(robot, alliance, mechanisms);
        driving.finishes = finishes;
        pad = driving.gamepad1;
        if (from != null) world.place(from);
        robot.connect(world);
        world.surround(robot);
        driving.prepare();
        for (int i = 0; i < 200; i++) {
            driving.tickBeforeStart();
            world.advance(0.010);
        }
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

    /** The robot stands in front of the same opening as from this place: as far from it, turned to it, and at most 30 degrees further around. */
    private void assertInFront(Pose usual) {
        assertTrue(world.truePose() + " instead of around " + usual, isInFront(usual));
    }

    private boolean isInFront(Pose usual) {
        Pose is = world.truePose();
        Vec2 opening = new Vec2(Math.copySign(16.46, usual.x), usual.y);
        double facing = Math.atan2(opening.y - is.y, opening.x - is.x);
        return Math.abs(is.distanceTo(opening) - usual.distanceTo(opening)) < 1.2 && Math.abs(Angles.wrap(is.heading - facing)) < Math.toRadians(3)
                && Math.abs(Angles.wrap(facing - usual.heading)) < Math.toRadians(32);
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
            assertInFront(alliance.pose(RIGHT));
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
            assertInFront(alliance.pose(LEFT));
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
        assertInFront(RIGHT);
        drive(2);
        assertEquals("balls launched", 0, game.launched);
    }

    /** Somebody stands there and can't be pushed away. Launching from anywhere else would miss. */
    @Test
    public void doesNotLaunchFromAnywhereElse() {
        for (int side = -1; side <= 1; side += 2) staysAt(RIGHT.x - 4, RIGHT.y + 13 * side);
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
        assertInFront(LEFT);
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
        assertInFront(RIGHT);
        assertEquals("balls launched", 2, game.launched);
    }

    /** A partner has tipped the HIVE, and the robot only finds that out when it stands in front of it. Nothing has to count balls for that. */
    @Test
    public void goesOnToTheOtherOpeningIfThisOneTurnsOutToBeDown() {
        Collector robot = new Collector(false);
        start(robot, Alliance.RED, null, RIGHT);
        world.simMotor("launcher").timeConstant = 3; // so it takes a while until the first ball can go
        pressB();
        drive(0.3);
        assertTrue("is going to launch there", isBusy() && !robot.pushes());
        pressLeft();
        until(12, robot::pushes);
        assertInFront(LEFT);
        double pushes = 0;
        for (; isBusy(); loop()) if (robot.pushes()) pushes += 0.010;
        assertEquals("seconds for all four", 1.4, pushes, 0.15);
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
        assertInFront(RIGHT);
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
                if (camera) assertTrue(usual + " s, with a camera " + left, left > usual + 0.5);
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

    /** Its partner gets there first, and this robot only sees that on its way. */
    @Test
    public void parksWhereItsPartnerIsNot() {
        SimRobot partner = new SimRobot(new Vec2[] {new Vec2(-62, -30), new Vec2(-44, -48), new Vec2(-25, -61)}, new double[] {1, 0, 0});
        world.others.add(partner.against(LENGTH, WIDTH));
        start(new Robot(true, new Biobuzz()), Alliance.RED, null, Pose.of(52, -40, 180));
        pressLeftTrigger();
        trip(12);
        assertTrue(world.truePose() + ", its partner at " + partner.x + ", " + partner.y, driving.teleport.isParked());
        assertTrue("the other half: " + world.truePose(), world.truePose().x < -40);
        assertEquals("times that it ran into its partner", 0, partner.hits);
    }

    /** Somebody who parks in the middle leaves less than half of it at either end. A few inches are enough. */
    @Test
    public void parksBesideOneInTheMiddle() {
        for (int side : new int[] {-1, 1}) {
            freshApp();
            SimRobot partner = SimRobot.parked(-35.25, -61).against(LENGTH, WIDTH);
            world.others.add(partner);
            start(new Robot(true, new Biobuzz()), Alliance.RED, null, Pose.of(-35.25 + 30 * side, -35, -90));
            drive(0.5);
            pressLeftTrigger();
            trip(12);
            assertTrue("" + world.truePose(), driving.teleport.isParked());
            assertEquals("times that it ran into its partner", 0, partner.hits);
        }
    }

    /** The same if it can't see its partner. */
    @Test
    public void parksBesideOneThatItRunsInto() {
        for (int x : new int[] {-25, -35, -45}) {
            for (Pose from : new Pose[] {RIGHT, Pose.of(-56, 0, 90)}) {
                freshApp();
                SimRobot partner = staysAt(x, -62);
                Robot robot = new Robot(false, new Biobuzz());
                start(robot, Alliance.RED, null, from);
                for (int times = 0; times < 3; times++) {
                    pressLeftTrigger();
                    double took = trip(12);
                    assertTrue(took + " s, " + world.truePose() + ", its partner at " + partner.x, driving.teleport.isParked());
                    world.place(from);
                    robot.drive.setPose(from);
                    drive(6);
                }
            }
        }
    }

    // ---- The end of a match ----------------------------------------------------------------------------------

    /** Another robot that nobody can push away. */
    private SimRobot staysAt(double x, double y) {
        SimRobot other = SimRobot.parked(x, y).against(LENGTH, WIDTH);
        other.givesWay = 0;
        world.others.add(other);
        return other;
    }

    /** Goes on until only so many seconds are left. */
    private void untilLeft(double seconds) {
        while (driving.teleport.secondsLeft() > seconds) loop();
    }

    /** Whoever holds the button until the end has launched everything that was in the robot, and has parked. Nobody has to look at a clock. */
    @Test
    public void finishesTheMatchWhileTheButtonIsHeld() {
        for (double left : new double[] {27, 18, 15}) {
            for (boolean sensor : new boolean[] {false, true}) {
                if (sensor == left < 16) continue;
                freshApp();
                Collector robot = sensor ? new Counting(true) : new Collector(true);
                standsBefore(robot, 8, Pose.of(50, 60, -90), 2);
                untilLeft(left);
                holds(2);
                until(left, robot::pushes);
                untilLeft(0.02);
                String what = left + " s, " + (sensor ? "a sensor, " : "") + world.truePose();
                assertTrue(what, driving.teleport.isParked());
                assertEquals("balls that are still in it: " + what, 0, robot.ballsInside().size());
                assertFalse("the driver has nothing to do: " + felt, felt.contains("4"));
            }
        }
    }

    /** The gamepad says when it is time. Then one button is enough, whatever robot it is. */
    @Test
    public void oneButtonFinishesTheMatch() {
        finishes = true;
        for (int kind = 0; kind < 3; kind++) {
            freshApp();
            OneRoller robot = ofKind(kind);
            standsBefore(robot, 4, OPEN, 2);
            picksUp(4);
            until(120, () -> felt.contains("4"));
            double left = driving.teleport.secondsLeft();
            assertTrue("it says so " + left + " s before the end", left > 8 && left < 16);
            drive(0.6);
            pressLeftTrigger();
            until(left, robot::pushes);
            assertInFront(RIGHT);
            until(left, driving.teleport::isParked);
            assertTrue("it is there " + driving.teleport.secondsLeft() + " s before the end", driving.teleport.secondsLeft() < 5);
            drive(0.3);
            assertEquals(0, robot.ballsInside().size());
            assertEquals("[4]", felt.toString());
        }
    }

    /** Without a ball, there is no reason to hurry. */
    @Test
    public void onlyParksIfThereIsNothingToLaunch() {
        finishes = true;
        Collector robot = standsBefore(0, true, OPEN);
        until(120, () -> felt.contains("4"));
        double left = driving.teleport.secondsLeft();
        assertTrue("it says so " + left + " s before the end", left > 4 && left < 8);
        pressLeftTrigger();
        while (!driving.teleport.isParked()) {
            loop();
            assertFalse(robot.pushes());
            assertTrue(driving.teleport.secondsLeft() > 0.5);
        }
        while (driving.teleport.secondsLeft() > 0.02) {
            loop();
            assertFalse("it is done", driving.teleport.isTimeToFinish());
        }
    }

    /** It stands in the LOADING ZONE already, but there is still something to launch. */
    @Test
    public void launchesFirstEvenIfItIsParked() {
        finishes = true;
        Collector robot = standsBefore(0, true, Pose.of(-35, -55, 90));
        robot.traffic().hasInside(4);
        until(120, () -> felt.contains("4"));
        assertTrue(driving.teleport.isParked());
        double left = driving.teleport.secondsLeft();
        pressLeftTrigger();
        until(left, robot::pushes);
        until(left, driving.teleport::isParked);
        assertEquals(0, robot.ballsInside().size());
    }

    /** One ball brings less than parking, and four of them more. */
    @Test
    public void doesWhatBringsMoreIfThereIsNoTimeForBoth() {
        finishes = true;
        for (int balls : new int[] {1, 4}) {
            freshApp();
            Collector robot = standsBefore(0, true, Pose.of(56, 25, -90), 2);
            robot.traffic().hasInside(balls);
            untilLeft(4.5);
            pressLeftTrigger();
            boolean launches = false;
            while (driving.teleport.secondsLeft() > 0.02) {
                loop();
                launches |= robot.pushes();
            }
            assertEquals(balls + " balls, at the end " + world.truePose(), balls == 4, launches);
            assertEquals(balls + " balls, at the end " + world.truePose(), balls == 1, driving.teleport.isParked());
            assertEquals(balls == 4 ? 0 : 1, robot.ballsInside().size());
        }
    }

    /** It can't be home in time any more. So even one ball is a reason to launch, but without any, it tries to get home all the same. */
    @Test
    public void launchesWhatItCanIfItIsTooLateToPark() {
        finishes = true;
        for (int balls = 0; balls < 3; balls++) {
            for (boolean holds : new boolean[] {false, true}) {
                freshApp();
                Collector robot = standsBefore(0, true, Pose.of(56, 15, -90), 2);
                robot.traffic().hasInside(balls);
                untilLeft(3);
                if (holds) holds(2);
                else pressLeftTrigger();
                if (balls == 0) {
                    drive(2.5);
                    assertTrue(world.truePose() + " after 2.5 s", world.truePose().distanceTo(Pose.of(-25, -55, 0)) < 70);
                    continue;
                }
                until(3, robot::pushes);
                assertInFront(RIGHT);
            }
        }
    }

    /** Two stand at the HIVE and don't go away. Then it still parks. */
    @Test
    public void goesHomeIfSomebodyKeepsItFromLaunching() {
        for (boolean holds : new boolean[] {false, true}) {
            finishes = true;
            freshApp();
            for (int side = -1; side <= 1; side += 2) staysAt(RIGHT.x - 4, RIGHT.y + 13 * side);
            Collector robot = standsBefore(2, true, Pose.of(50, 50, 180), 2);
            picksUp(2);
            untilLeft(14);
            if (holds) holds(2);
            else pressLeftTrigger();
            while (driving.teleport.secondsLeft() > 0.02) {
                loop();
                assertFalse(robot.pushes());
            }
            assertTrue("" + world.truePose(), driving.teleport.isParked());
            assertEquals(2, robot.ballsInside().size());
        }
    }

    /** If nothing counts the balls, there may be some once the intake has run. Without a camera, it is there as quickly as planned all the same. */
    @Test
    public void withoutACounterItLaunchesIfTheIntakeHasRun() {
        finishes = true;
        for (int times = 0; times < 3; times++) {
            boolean runs = times == 1;
            freshApp();
            Collector robot = standsBefore(0, false, OPEN);
            holds(times > 0 ? 1 : 0);
            drive(1);
            holds(0);
            if (times == 2) { // it launches them long before the end
                pressX();
                trip(20);
                assertInFront(RIGHT);
            }
            until(120, () -> felt.contains("4"));
            double left = driving.teleport.secondsLeft();
            pressLeftTrigger();
            double pushes = 0, spare = 0;
            while (driving.teleport.secondsLeft() > 0.02) {
                loop();
                if (robot.pushes()) pushes += 0.010;
                if (!driving.teleport.isParked()) spare = driving.teleport.secondsLeft();
            }
            assertEquals("seconds, " + left + " s before the end", runs ? 4 * 0.35 : 0, pushes, 0.05);
            assertTrue("" + world.truePose(), driving.teleport.isParked());
            assertTrue("it is home " + spare + " s before the end", spare > 2);
        }
    }

    /** Whoever has pushed through all the time still does that at the end. */
    @Test
    public void drivesTheLastTripLikeTheOneBefore() {
        finishes = true;
        for (boolean pushes : new boolean[] {false, true}) {
            freshApp();
            Collector robot = standsBefore(0, true, FROM);
            robot.traffic().hasInside(1);
            if (pushes) pressB();
            else pressX();
            trip(10);
            world.place(FROM);
            robot.drive.setPose(FROM);
            SimRobot other = SimRobot.parked(RIGHT.x, RIGHT.y).against(LENGTH, WIDTH);
            world.others.add(other);
            robot.traffic().hasInside(4);
            drive(0.5);
            pressLeftTrigger();
            until(10, robot::pushes);
            assertEquals("it ran into the other one", pushes, other.hits > 0);
        }
    }

    /** A robot may not move by itself after the match (rule G404). So whatever it is still doing at 0:00 ends then. */
    @Test
    public void stopsWhenTheMatchIsOver() {
        finishes = true;
        for (boolean holds : new boolean[] {false, true}) {
            for (boolean launches : new boolean[] {false, true}) {
                freshApp();
                Collector robot = new Slow();
                standsBefore(robot, 0, launches ? RIGHT : OPEN, 2);
                if (launches) robot.traffic().hasInside(4);
                untilLeft(launches ? 4.2 : 1.6);
                if (holds) holds(2);
                else pressLeftTrigger();
                Pose before = world.truePose();
                untilLeft(0);
                String what = (holds ? "held, " : "") + (launches ? "launches" : "drives home");
                if (launches) assertTrue(what, robot.pushes());
                else assertTrue(what, world.truePose().distanceTo(before) > 10);
                drive(0.6);
                before = world.truePose();
                for (int i = 0; i < 100; i++) {
                    loop();
                    assertFalse(what, robot.pushes());
                    assertEquals(what, 0, world.truePose().distanceTo(before), 0.3);
                }
                assertFalse(what, driving.teleport.isParked());
                assertTrue(driving.teleport.status(), driving.teleport.status().contains("0:00"));
                holds(0);
                pressLeftTrigger(); // whoever only practices goes on
                until(12, driving.teleport::isParked);
                assertFalse(driving.teleport.status(), driving.teleport.status().contains("0:00"));
            }
        }
    }

    /** After two minutes, nobody plays a match any more. So then no clock ends anything. */
    @Test
    public void practiceGoesOn() {
        finishes = true;
        Collector robot = standsBefore(8, true, OPEN);
        untilLeft(0);
        drive(1);
        holds(2);
        for (int times = 0; times < 2; times++) {
            until(20, robot::pushes);
            until(5, () -> !robot.pushes());
        }
        holds(0);
        drive(0.2);
        assertFalse(driving.teleport.isParked());
        assertFalse(driving.teleport.isTimeToFinish());
        world.loose.add(Biobuzz.POLLEN, world.truePose().x + 20, world.truePose().y - 30);
        robot.traffic().hasInside(2);
        pressLeftTrigger();
        until(10, robot::pushes);
        until(20, driving.teleport::isParked);
    }

    /** Needs longer for its balls than most. */
    private static final class Slow extends Collector implements BiobuzzRobot {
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
            return Commands.waitSeconds(1.5).then(feeder.in().timeout(0.7 * balls));
        }
    }

    /** The first launch takes longer than it thought. But what it has begun to launch, it launches. */
    @Test
    public void endsTheLaunchThatItHasBegun() {
        finishes = true;
        Slow robot = new Slow();
        standsBefore(robot, 3, RIGHT, 2);
        robot.traffic().hasInside(4);
        untilLeft(5.2);
        pressLeftTrigger();
        int pushes = 0;
        while (driving.teleport.secondsLeft() > 0.02) {
            loop();
            if (robot.pushes()) pushes++;
        }
        assertEquals("seconds that it pushed balls into the launcher", 0.7 * 4, 0.01 * pushes, 0.05);
    }

    /** It has to begin sooner then. It knows that after its first launch. */
    @Test
    public void knowsHowLongALaunchTakes() {
        finishes = true;
        double[] left = new double[2];
        for (int times = 0; times < 2; times++) {
            freshApp();
            Slow robot = new Slow();
            standsBefore(robot, 3, RIGHT, 2);
            robot.traffic().hasInside(4);
            if (times == 1) {
                pressX();
                until(9, robot::pushes);
                until(9, () -> !robot.pushes());
                drive(0.2);
                robot.traffic().hasInside(4);
            }
            until(120, () -> felt.contains("4"));
            left[times] = driving.teleport.secondsLeft();
        }
        assertEquals("seconds", 1 + 4 * 0.35, left[1] - left[0], 0.3);
    }

    /** Two hold it up each time, so its trips take longer than planned. The last one may, too, so it begins with that sooner. */
    @Test
    public void knowsHowMuchLongerItsTripsTake() {
        finishes = true;
        double[] left = new double[2];
        for (int times = 0; times < 2; times++) {
            freshApp();
            Collector robot = standsBefore(0, true, FROM);
            for (int i = 0; i < 3; i++) {
                for (int x = 34; x <= 56 && times == 1; x += 22) world.others.add(SimRobot.parked(x, 14).against(LENGTH, WIDTH));
                robot.traffic().hasInside(4);
                pressX();
                drive(4);
                world.others.clear();
                trip(20);
                assertEquals("balls launched", 0, robot.ballsInside().size());
                world.place(FROM);
                robot.drive.setPose(FROM);
                drive(0.5);
            }
            robot.traffic().hasInside(4);
            until(120, () -> felt.contains("4"));
            left[times] = driving.teleport.secondsLeft();
        }
        assertTrue("it begins " + (left[1] - left[0]) + " s sooner", left[1] > left[0] + 1.5);
    }

    /** It is parked, but the driver still plays with the button. */
    @Test
    public void staysInTheZoneInTheLastSeconds() {
        standsBefore(8, true, OPEN);
        untilLeft(20);
        holds(2);
        until(20, driving.teleport::isParked);
        while (driving.teleport.secondsLeft() > 0.02) {
            holds(driving.teleport.secondsLeft() % 0.6 < 0.3 ? 2 : 0);
            loop();
            assertTrue("" + world.truePose(), driving.teleport.isParked());
        }
    }

    /** As long as the driver holds the button, nobody has to say anything. */
    @Test
    public void saysThatItIsTimeOnceTheDriverLetsGo() {
        finishes = true;
        standsBefore(8, true, OPEN);
        untilLeft(20);
        holds(2);
        until(20, driving.teleport::isTimeToFinish);
        drive(0.3);
        assertFalse(felt.toString(), felt.contains("4"));
        holds(0);
        drive(0.1);
        assertTrue(felt.toString(), felt.contains("4"));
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

    /** Somebody has said how far around the opening the robot may go. That goes on once a driver has shown the place. */
    @Test
    public void keepsHowFarAroundItMayGo() {
        start(new Robot(false, new Biobuzz().launchesAround(15)), Alliance.RED, null, Pose.of(38, -30, 145));
        pad.dpad_up = true;
        drive(1.2);
        assertTrue(driving.teleport.status(), driving.teleport.status().contains("Biobuzz().launchesFrom(38.0, -30.0, 145).launchesAround(15));"));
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

    /** The robot launches from wherever around the opening it is soonest, unless the team doesn't want that. */
    @Test
    public void launchesFromWhereItIsSoonest() {
        for (Alliance alliance : Alliance.values()) {
            for (Pose from : new Pose[] {FROM, Pose.of(56, -50, 90), Pose.of(-55, 45, 0)}) {
                double[] took = new double[2];
                for (int i = 0; i < 2; i++) {
                    freshApp();
                    game = new SimBiobuzz(world, alliance, LENGTH, WIDTH, 1);
                    start(new Robot(false, i == 0 ? new Biobuzz().launchesAround(0) : new Biobuzz()), alliance, game, alliance.pose(from));
                    pressB();
                    took[i] = trip(12);
                    assertEquals("balls launched", 4, game.launched);
                    if (i == 0) assertAt(alliance.pose(RIGHT));
                }
                assertInFront(alliance.pose(RIGHT));
                Pose is = alliance.pose(world.truePose()); // as red sees it
                assertTrue("from " + from + " to " + is, (is.y - RIGHT.y) * (from.y - RIGHT.y) > 0);
                assertTrue("from " + from + " in " + took[1] + " instead of " + took[0] + " s", took[1] < took[0] - (from.x > 0 ? 0.2 : 0.05));
            }
        }
    }

    /** A driver has shown the place, or Robot.java says it. Launching from anywhere else might miss, unless the team says that it doesn't. */
    @Test
    public void launchesExactlyFromThePlaceThatSomebodyHasSaid() {
        for (boolean around : new boolean[] {false, true}) {
            Pose said = Pose.of(47, -14, 178);
            Biobuzz rules = new Biobuzz().launchesFrom(said.x, said.y, said.headingDegrees());
            if (around) rules.launchesAround(30);
            freshApp();
            start(new Robot(false, rules), Alliance.RED, new SimBiobuzz(world, Alliance.RED, LENGTH, WIDTH, 1), FROM);
            pressB();
            trip(12);
            assertInFront(said);
            assertEquals("inches from there", around ? 15 : 0, world.truePose().distanceTo(said), 1);
        }
    }

    /** From the places further around the opening, it only launches if somebody is in its way. So it doesn't collect balls toward them. */
    @Test
    public void knowsFromWhereItUsuallyLaunches() {
        double[] around = {Double.NaN, 0, 15, 30, 45, -30};
        int[] places = {5, 1, 3, 5, 7, 1}, saidPlaces = {1, 1, 3, 5, 7, 1};
        for (int i = 0; i < around.length; i++) {
            for (boolean said : new boolean[] {false, true}) {
                Biobuzz rules = said ? new Biobuzz().launchesFrom(RIGHT.x, RIGHT.y, 180) : new Biobuzz();
                if (i > 0) rules.launchesAround(around[i]);
                LaunchPlaces all = new LaunchPlaces(new Robot(false, rules), Alliance.RED, LaunchPlaces.USUAL);
                assertEquals(around[i] + (said ? " around" : ""), said ? saidPlaces[i] : places[i], all.near(true).size());
                assertEquals("all that there are", 7, all.at(true).size());
                assertEquals("the usual one first", 0, all.near(true).get(0).distanceTo(RIGHT), 0.01);
            }
        }
    }

    /** One ball lies to its left and one to its right. The last one that it takes is the one closer to where it launches next. */
    @Test
    public void collectsTowardTheOpeningThatIsUp() {
        for (int side = -1; side <= 1; side += 2) {
            freshApp();
            standsBefore(0, true, Pose.of(0, 62, -90));
            for (int x : new int[] {-9, 9}) world.loose.add(Biobuzz.POLLEN, x, 34);
            drive(0.5);
            if (side < 0) pressLeft();
            else pressRight();
            holds(1);
            until(6, () -> world.loose.all.size() == 1);
            assertEquals("side of the last ball", side, Math.signum(world.loose.all.get(0).x), 0);
        }
    }

    @Test
    public void inSafeModeItTakesAPlaceBesideAnotherRobot() {
        for (Biobuzz rules : new Biobuzz[] {new Biobuzz(), new Biobuzz().launchesFrom(RIGHT.x, RIGHT.y, RIGHT.headingDegrees())}) {
            freshApp();
            SimRobot other = SimRobot.parked(46, -20).against(LENGTH, WIDTH);
            game = new SimBiobuzz(world, Alliance.RED, LENGTH, WIDTH, 1);
            world.others.add(other);
            start(new Robot(true, rules), Alliance.RED, game, FROM);
            pressX();
            trip(15);
            assertEquals("times that it ran into the other one", 0, other.hits);
            assertEquals("balls launched", 4, game.launched);
            assertEquals("as far from the opening as always", 27.5, world.truePose().distanceTo(Biobuzz.hive(Alliance.RED, true)), 1);
            assertTrue("" + world.truePose(), world.truePose().distanceTo(RIGHT) > 5);
        }
    }

    /** After its last launch it has to get home. So that one isn't where it is soonest, but where it gets home soonest from. */
    @Test
    public void launchesOnItsWayHomeTheLastTime() {
        finishes = true;
        Pose onItsWay = Pose.of(56, -30, 90);
        for (Pose from : new Pose[] {FROM, onItsWay}) {
            for (boolean isLast : new boolean[] {false, true}) {
                freshApp();
                game = new SimBiobuzz(world, Alliance.RED, LENGTH, WIDTH, 1);
                game.counts = true;
                start(new Robot(false, new Biobuzz()), Alliance.RED, game, from);
                untilLeft(12);
                if (isLast) pressLeftTrigger();
                else pressB();
                until(6, () -> game.launched == 1);
                assertInFront(RIGHT);
                double further = world.truePose().y - RIGHT.y;
                String where = "from " + from + (isLast ? " and then home " : " ") + world.truePose();
                if (from == onItsWay) assertTrue(where, further < -3);
                else assertEquals(where, !isLast, further > 1);
            }
            until(8, driving.teleport::isParked);
        }
    }

    /** Somebody has broken down right where it launches from. So it goes further around the opening than it usually would. */
    @Test
    public void launchesPastOneThatStaysAtItsPlace() {
        for (Pose taken : new Pose[] {RIGHT, Pose.of(43, -20, 165)}) {
            freshApp();
            SimRobot other = staysAt(taken.x, taken.y);
            game = new SimBiobuzz(world, Alliance.RED, LENGTH, WIDTH, 1);
            start(new Robot(true, new Biobuzz()), Alliance.RED, game, FROM);
            pressX();
            double took = trip(20);
            assertEquals("times that it ran into the other one", 0, other.hits);
            assertEquals("balls launched after " + took + " s at " + world.truePose(), 4, game.launched);
            assertEquals("as far from the opening as always", 27.5, world.truePose().distanceTo(Biobuzz.hive(Alliance.RED, true)), 1);
        }
    }

    /** From far around the opening, that looks narrow. So the robot only goes there if it would have to wait otherwise. */
    @Test
    public void onlyGoesFarAroundIfItHasToWait() {
        start(new Robot(false, new Biobuzz()), Alliance.RED, null, FROM);
        LaunchPlaces places = new LaunchPlaces(driving.robot, Alliance.RED, LaunchPlaces.USUAL);
        List<LaunchPlaces.Place> all = places.at(true);
        assertEquals("the usual one comes first", 0, all.get(0).pose.distanceTo(RIGHT), 0.1);
        for (LaunchPlaces.Place p : all) {
            double further = Math.abs(Math.toDegrees(Angles.wrap(p.pose.heading - RIGHT.heading)));
            assertEquals(further + " degrees further around", further > 31, p.costs > 1);
        }
    }

    /** Without a camera, or if it pushes, it only finds out when it is there that nobody can push that one away. */
    @Test
    public void launchesPastOneThatItRunsInto() {
        for (boolean safe : new boolean[] {false, true}) {
            for (Pose from : new Pose[] {FROM, Pose.of(56, -45, 90), Pose.of(-30, 40, 0)}) {
                freshApp();
                staysAt(RIGHT.x, RIGHT.y);
                game = new SimBiobuzz(world, Alliance.RED, LENGTH, WIDTH, 1);
                start(new Robot(false, new Biobuzz()), Alliance.RED, game, from);
                for (int times = 1; times <= 3; times++) {
                    game.held = 4;
                    if (safe) pressX();
                    else pressB();
                    double took = trip(20);
                    assertEquals("balls launched after " + took + " s at " + world.truePose(), 4 * times, game.launched);
                    assertEquals("as far from the opening as always", 27.5, world.truePose().distanceTo(Biobuzz.hive(Alliance.RED, true)), 1.5);
                    if (times > 1) assertTrue("it is right beside that place already, and needs " + took + " s", took < 5.5);
                    drive(6); // by then it doesn't remember any more where the other one stands
                }
            }
        }
    }

    @Test
    public void withoutAPlaceItSaysWhatToDo() {
        start(new Robot(false, new Biobuzz()), Alliance.RED, new SimBiobuzz(world, Alliance.RED, LENGTH, WIDTH, 1), null);
        pressB();
        drive(0.3);
        assertFalse(isBusy());
        assertTrue(driving.teleport.status(), driving.teleport.status().contains("corner"));
        holdsBackInTheCorner();
        pressB();
        trip(12);
        assertInFront(RIGHT);
    }

    private static final String CORNER = "put it into the corner at your left hand, its back against your wall, and hold BACK for a second.";

    private void holdsBackInTheCorner() {
        world.place(Pose.of(-70.67 + WIDTH / 2, -70.67 + LENGTH / 2, 90));
        pad.back = true;
        drive(1.2);
        pad.back = false;
    }

    /** A driver has to know before START that the buttons won't do anything yet. */
    @Test
    public void remindsOfAPlaceThatNobodyKnows() {
        for (boolean camera : new boolean[] {false, true}) {
            freshApp();
            pressInit(new Robot(camera, new Biobuzz()), Alliance.RED, null, Pose.of(-60, -58, -90)); // it looks at the wall
            String says = "THE ROBOT DOESN'T KNOW WHERE IT IS, so it can't drive by itself. "
                    + (camera ? "Let its camera see the HIVE, or " : "Run an autonomous first, or ") + CORNER;
            assertEquals("READY. Press START.\n" + says, robot.status());
            driving.startPressed();
            drive(0.1);
            assertTrue(driving.teleport.status(), driving.teleport.status().startsWith(says + "\nThe opening on your "));
            holdsBackInTheCorner();
            assertTrue(driving.teleport.status(), driving.teleport.status().startsWith("The opening on your "));
        }
    }

    /** Somebody who sees the robot steers it there. The sticks go by where the robot believes that its front points. */
    private void steerTo(Pose place) {
        for (double end = world.sim.seconds() + 8; world.sim.seconds() < end; loop()) {
            Pose p = world.truePose();
            double away = p.distanceTo(place), off = Angles.wrap(place.heading - p.heading), v = Math.min(0.6, away / 20);
            if (away < 4 && Math.abs(off) < 0.15) break;
            double to = Math.atan2(place.y - p.y, place.x - p.x) - p.heading + robot.pose().heading - Math.toRadians(driving.alliance.driverFacing());
            pad.left_stick_y = (float) (-v * Math.cos(to));
            pad.left_stick_x = (float) (-v * Math.sin(to));
            pad.right_stick_x = (float) -Math.max(-0.5, Math.min(0.5, 0.6 * off));
        }
        pad.left_stick_y = pad.left_stick_x = pad.right_stick_x = 0;
    }

    /** Nobody has measured where its camera sits, no autonomous ran before, and nobody puts it into the corner. */
    @Test
    public void theButtonWorksOnceItsCameraHasSeenTheHiveForAWhile() {
        class WithCamera extends Robot {
            WithCamera() {
                super(false, new Biobuzz());
                webcam("camera");
            }
        }
        for (Alliance alliance : Alliance.values()) {
            freshApp();
            world.cameraAt = CameraMount.at(6.3, -0.7, 9.6).yawLeft(2).pitchUp(37);
            game = new SimBiobuzz(world, alliance, LENGTH, WIDTH, 1);
            pressInit(new WithCamera(), alliance, game, alliance.pose(Pose.of(50, -58, 120)));
            String says = "THE ROBOT DOESN'T KNOW WHERE IT IS, so it can't drive by itself. Drive around and turn a little while its camera sees the HIVE, or "
                    + CORNER;
            assertEquals("READY. Press START.\n" + says, robot.status());
            driving.startPressed();
            began = world.sim.seconds();
            pressB();
            drive(0.3);
            assertFalse(isBusy());
            assertEquals("[1]", felt.toString());
            assertTrue(driving.teleport.status(), driving.teleport.status().startsWith(says));

            for (double[] to : new double[][] {{54, -36, 155}, {46, -10, 178}, {56, 24, 218}, {48, 44, 215}, {57, 8, 185}}) {
                steerTo(alliance.pose(Pose.of(to[0], to[1], to[2])));
            }
            assertEquals(0, robot.pose().distanceTo(world.truePose()), 1.5);
            assertTrue(driving.teleport.status(), driving.teleport.status().startsWith("The opening on your "));
            felt.clear();
            pressB();
            double seconds = trip(12);
            assertTrue("it took " + seconds + " s", seconds < 6);
            assertInFront(alliance.pose(RIGHT));
            assertEquals("balls launched", 4, game.launched);
            assertEquals("into the opening that is down", 0, game.wrongSide);
            assertEquals("[long]", felt.toString());
        }
    }

    /** Somebody has carried it off the field since the autonomous. There is no way from there, and that is not because something is in the way. */
    @Test
    public void outsideOfTheFieldItSaysSo() {
        start(new Robot(false, new Biobuzz()), Alliance.RED, new SimBiobuzz(world, Alliance.RED, LENGTH, WIDTH, 1), null);
        robot.drive.setPose(Pose.of(106, 1, 93));
        for (Runnable press : Arrays.<Runnable>asList(this::pressX, this::pressB, this::pressLeftTrigger)) {
            felt.clear();
            press.run();
            drive(0.3);
            assertFalse(isBusy());
            assertEquals("[1]", felt.toString());
            assertTrue(driving.teleport.status(), driving.teleport.status().startsWith("THE ROBOT THINKS THAT IT IS OUTSIDE OF THE FIELD, so it can't"
                    + " drive by itself. Run an autonomous first, or " + CORNER));
        }
        holdsBackInTheCorner();
        pressB();
        trip(12);
        assertInFront(RIGHT);
    }

    @Test
    public void withoutAPlaceItDoesNotDriveHome() {
        for (boolean both : new boolean[] {false, true}) {
            freshApp();
            finishes = both;
            start(new Robot(false, new Biobuzz()), Alliance.RED, new SimBiobuzz(world, Alliance.RED, LENGTH, WIDTH, 1), null);
            Pose here = world.truePose();
            pressLeftTrigger();
            drive(0.5);
            assertFalse(isBusy());
            assertTrue(driving.teleport.status(), driving.teleport.status().contains("corner"));
            assertTrue("" + felt, felt.contains("1"));
            assertEquals("inches", 0, world.truePose().distanceTo(here), 0.5);
        }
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
            boolean there = isInFront(Pose.of(46.46, -12.75, 180));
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
        assertInFront(Pose.of(46.46, -12.75, 180));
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
        assertInFront(launchesWith(3000));
        for (int i = 0; i < 3; i++) press2(true);
        assertInFront(launchesWith(3150));
        press2(false);
        assertInFront(launchesWith(3100));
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

    /** Its launcher sits on a turret, which needs half a second longer than the robot. It also has a lift. */
    private static final class WithTurret extends Robot {
        final Flywheel launcher = add(new Flywheel("launcher").ticksPerTurn(28).shot(28, 3000));
        final Roller intake = add(new Roller("intake")), feeder = add(new Roller("feeder"));
        final PositionMotor turret = add(PositionMotor.turret("turret").ticksPerUnit(10).limits(-170, 170).speed(0.3));
        final PositionMotor lift = add(PositionMotor.lift("lift").ticksPerUnit(100).limits(0, 20));

        WithTurret(double faces) {
            super(false, new Biobuzz().launchesFrom(40.3, -26.5, faces));
        }
    }

    /** At its place, the robot doesn't face the opening. So the turret has to point there, and it does for as long as balls go into the launcher. */
    @Test
    public void pointsItsTurretAtTheOpening() {
        for (double faces : new double[] {180, 140, -90}) {
            for (int side = -1; side <= 1; side += 2) {
                freshApp();
                WithTurret robot = new WithTurret(faces);
                world.motor("turret");
                world.simMotor("turret").moveTo(0); // straight ahead, as before a match
                world.motor("lift");
                world.simMotor("lift").moveTo(0);
                start(robot, Alliance.RED, null, Pose.of(FROM.x * side, FROM.y, FROM.headingDegrees()));
                if (side < 0) pressLeft();
                pressB();
                until(6, () -> robot.feeder.power() > 0);
                double worst = 0, before = robot.turret.goal(), follows = 0;
                assertEquals("where the turret is when the launch begins", before, world.simMotor("turret").truePosition() / 10, 2);
                world.sim.bump(0, 25, 0); // somebody pushes the robot
                for (int i = 0; i < 80; i++, loop()) follows = Math.max(follows, Math.abs(robot.turret.goal() - before));
                for (; robot.feeder.power() > 0; loop()) {
                    Pose is = world.truePose();
                    double opening = Math.toDegrees(Math.atan2(RIGHT.y - is.y, 16.46 * side - is.x) - is.heading);
                    double off = Math.IEEEremainder(world.simMotor("turret").truePosition() / 10 - opening, 360);
                    worst = Math.max(worst, Math.abs(off));
                }
                String where = "with its front at " + faces + " for the right side, on side " + side + ", ";
                assertTrue(where + "it points " + worst + " degrees past the middle", worst < 4); // 2 inches at the opening
                assertTrue(where + "it follows the opening by " + follows + " degrees", follows > 1);
                assertEquals("the lift stays where it is", 0, world.simMotor("lift").truePosition() / 100, 0.1);
                assertEquals("[]", robot.problems().toString());
            }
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
        world.loose.inside.clear();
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
        assertTrue(driving.teleport.status(), driving.teleport.status().contains("4 balls, and more are not allowed. Press again if it miscounted."));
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

    /** A sensor sits right behind its intake, so each ball passes it. */
    private static final class Counting extends Collector {
        final Sensor beam = add(new Sensor("beam").countsBalls());

        Counting(boolean camera) {
            super(camera);
        }
    }

    /** One more after four single ones, or two that lie side by side and touch the intake together. */
    private void addsTheLastOnes(boolean together) {
        world.loose.add(Biobuzz.POLLEN, OPEN.x + 49, OPEN.y + (together ? 1.45 : 0));
        world.loose.add(Biobuzz.POLLEN, OPEN.x + (together ? 49 : 55), OPEN.y + (together ? -1.45 : 0));
        drive(0.5);
    }

    /** Nobody counts the balls but the sensor, because this robot has no camera. The driver steers it over them. */
    @Test
    public void oneSensorIsEnoughToStopAfterTheFourth() {
        Counting robot = new Counting(false);
        standsBefore(robot, 3, OPEN, 0);
        addsTheLastOnes(false);
        assertTrue(driving.teleport.status(), driving.teleport.status().contains("Balls: 0 in the robot."));
        holds(1);
        pad.left_stick_x = 0.3f; // the red driver stands on the left side of the audience, so that is along the field
        until(12, () -> robot.ballsInside().size() == 2);
        assertTrue(driving.teleport.status(), driving.teleport.status().contains("Balls: 2 in the robot."));
        until(12, () -> robot.ballsInside().size() == 4);
        double began = world.sim.seconds();
        until(1, () -> !robot.collects());
        assertTrue("the intake stops as soon as the ball has passed the sensor", world.sim.seconds() - began < 0.12);
        drive(2);
        assertEquals("[long]", felt.toString());
        assertEquals("the robot goes on over the last one", 1, world.loose.all.size());
        assertEquals(4, world.loose.inside.size());
        assertEquals(4, robot.ballsInside().size());
    }

    /** The last two get in together. The rules allow only four, so the intake turns around until the fifth one is out again. */
    @Test
    public void givesTheFifthOneBackAtOnce() {
        double[] seconds = {0.06, 0.06, 0.02, 0.12}; // light intakes turn around sooner than heavy ones
        for (int i = 0; i < seconds.length; i++) {
            freshApp();
            boolean camera = i == 1;
            Counting robot = new Counting(camera);
            standsBefore(robot, 3, OPEN, 0);
            world.loose.intake.timeConstant = seconds[i];
            addsTheLastOnes(true);
            pad.left_stick_x = 0.3f; // it would find a way that takes only one of them
            drive(0.1);
            holds(1);
            until(12, () -> world.loose.inside.size() == 5);
            double began = world.sim.seconds();
            pad.left_stick_x = 0;
            until(1, () -> world.loose.inside.size() == 4);
            assertTrue("it had five for " + (world.sim.seconds() - began) + " s", world.sim.seconds() - began < 0.6);
            drive(0.5);
            assertFalse(robot.collects() || robot.intake.power() < 0);
            assertEquals("[long]", felt.toString());
            drive(1.5);
            assertEquals("a camera sees that one again, but that is no news", 4, robot.ballsInside().size());
            assertEquals(4, world.loose.inside.size());
            assertFalse("the fourth one hasn't stayed in front of the sensor", robot.beam.sees());
        }
    }

    /** Heavy rollers go on turning for a while. Turned around too soon, the robot would take a ball that still gets in for one that gets out. */
    @Test
    public void aHeavyIntakeGivesTheFifthOneBack() {
        for (double seconds = 0.1; seconds < 0.21; seconds += 0.05) {
            for (double ahead = 0; ahead < 2.5; ahead += 0.4) {
                freshApp();
                Counting robot = new Counting(false);
                standsBefore(robot, 3, OPEN, 0);
                world.loose.intake.timeConstant = seconds;
                double aside = Math.sqrt(2.9 * 2.9 - ahead * ahead) / 2; // they touch
                world.loose.add(Biobuzz.POLLEN, OPEN.x + 49, OPEN.y + aside);
                world.loose.add(Biobuzz.POLLEN, OPEN.x + 49 + ahead, OPEN.y - aside);
                pad.left_stick_x = 0.3f;
                holds(1);
                until(12, () -> felt.contains("long"));
                pad.left_stick_x = 0;
                drive(2);
                String when = seconds + " s, the fifth one " + ahead + " in behind the fourth one";
                assertEquals(when, 4, world.loose.inside.size());
                assertEquals(when, 4, robot.traffic().surelyHolds());
            }
        }
    }

    /** The driver lets go of the button as soon as the fifth one is in, or a moment before. The intake still gets clear. */
    @Test
    public void getsClearAlthoughTheDriverHasLetGo() {
        for (int balls = 3; balls <= 5; balls++) {
            freshApp();
            Counting robot = new Counting(false);
            standsBefore(robot, 3, OPEN, 0);
            addsTheLastOnes(true);
            pad.left_stick_x = 0.3f;
            drive(0.1);
            holds(1);
            int its = balls;
            until(12, () -> world.loose.inside.size() == its && (its > 3 || robot.traffic().surelyHolds() == 3 && !robot.beam.sees()));
            holds(0);
            pad.left_stick_x = 0;
            if (balls == 3) { // the intake turns on for a moment, and two more get in
                SimSensor beam = world.simSensor("beam");
                for (int i = 0; i < 4; i++) {
                    drive(0.05);
                    beam.covered = i % 2 == 0;
                }
                drive(0.05);
                assertEquals(5, robot.traffic().surelyHolds());
            }
            until(1, () -> robot.intake.power() < 0);
            drive(2);
            if (balls > 3) assertEquals(4, world.loose.inside.size());
            assertEquals(4, robot.traffic().surelyHolds());
            assertEquals(0, robot.intake.power(), 0);
        }
    }

    /** There is still room for two when the driver lets go. So nothing has to get out, and nothing more comes in. */
    @Test
    public void theIntakeStaysOffWhileThereIsRoom() {
        Counting robot = new Counting(false);
        standsBefore(robot, 3, OPEN, 0);
        pad.left_stick_x = 0.3f;
        holds(1);
        until(12, () -> robot.traffic().surelyHolds() == 2 && !robot.beam.sees());
        holds(0);
        pad.left_stick_x = 0;
        for (int i = 0; i < 200; i++) {
            loop();
            assertEquals(0, robot.intake.power(), 0);
        }
        assertEquals(2, world.loose.inside.size());
    }

    /** The driver presses the button once more right after the long buzz. The robot says no, and its intake gets clear all the same. */
    @Test
    public void getsClearAlthoughTheDriverPressesAgain() {
        for (double seconds = 0.05; seconds < 0.6; seconds += 0.1) {
            freshApp();
            Counting robot = new Counting(false);
            standsBefore(robot, 3, OPEN, 0);
            addsTheLastOnes(true);
            pad.left_stick_x = 0.3f;
            holds(1);
            until(12, () -> felt.contains("long"));
            holds(0);
            pad.left_stick_x = 0;
            drive(seconds);
            holds(1);
            drive(0.1);
            if (seconds < 0.2) assertEquals("[long, 1]", felt.toString()); // later, the fourth one may just be on its way out, too
            holds(0);
            drive(2);
            assertEquals("after " + seconds + " s", 4, world.loose.inside.size());
            assertEquals(0, robot.intake.power(), 0);
        }
    }

    /** The robot sets off right away, while its intake gets clear. If that also pushes the balls into the launcher, that begins to turn after it. */
    @Test
    public void setsOutWhileTheIntakeGetsClear() {
        class Single extends OneRoller {
            Single() {
                super(true);
                add(new Sensor("beam").countsBalls());
            }
        }
        for (boolean single : new boolean[] {true, false}) {
            freshApp();
            OneRoller robot = single ? new Single() : new Counting(true);
            standsBefore(robot, 3, OPEN, 0);
            addsTheLastOnes(false);
            world.simMotor("launcher").timeConstant = 1;
            holds(2);
            until(12, () -> felt.contains("long"));
            double began = world.sim.seconds(), back = 0, drives = 0, spins = 0, stands = 0;
            for (int i = 0; i < 150; i++) {
                loop();
                double now = world.sim.seconds() - began;
                if (robot.intake.power() < 0) back = now;
                if (robot.intake.power() != 0) stands = now;
                if (drives == 0 && world.sim.trueVelocity().speed() > 3) drives = now;
                if (spins == 0 && robot.launcher.targetRpm() > 0) spins = now;
            }
            assertTrue("it has turned around until " + back, back > 0.2 && back < 0.8);
            assertTrue("it drives after " + drives + " s, and the intake is clear after " + stands, drives < 0.3 && drives < stands);
            assertTrue("the launcher spins after " + spins + " s, and the intake is clear after " + stands, single ? spins > stands : spins < 0.1);
            until(12, () -> world.loose.inside.isEmpty());
            assertTrue("it has launched them at " + world.truePose(), isInFront(RIGHT) || isInFront(LEFT));
            holds(0);
        }
    }

    /** In a sequence, the next step may need the intake. So that gets clear before it begins. */
    @Test
    public void getsClearBeforeTheNextStep() {
        Counting robot = new Counting(false);
        standsBefore(robot, 3, OPEN, 0);
        addsTheLastOnes(true);
        double[] next = {0};
        boolean[] back = {false};
        robot.run(driving.teleport.collect().then(Commands.run(() -> next[0] = world.sim.seconds())));
        pad.left_stick_x = 0.3f;
        until(12, () -> world.loose.inside.size() == 5);
        pad.left_stick_x = 0;
        until(2, () -> {
            back[0] |= robot.intake.power() < 0;
            return next[0] > 0;
        });
        assertTrue(back[0]);
        assertEquals(4, world.loose.inside.size());
        assertEquals("[long]", felt.toString());
        drive(1);
        assertEquals("once is enough", 0, robot.intake.power(), 0);
    }

    /** Somebody stops such a sequence while the intake gets clear. It still does. */
    @Test
    public void getsClearAfterTheSequenceHasBeenStopped() {
        Counting robot = new Counting(false);
        standsBefore(robot, 3, OPEN, 0);
        addsTheLastOnes(true);
        Command all = driving.teleport.collect().then(Commands.waitSeconds(9));
        robot.run(all);
        pad.left_stick_x = 0.3f;
        until(12, () -> felt.contains("long"));
        pad.left_stick_x = 0;
        drive(0.05);
        robot.scheduler().cancel(all);
        assertEquals(5, world.loose.inside.size());
        drive(2);
        assertEquals(4, world.loose.inside.size());
        assertEquals(0, robot.intake.power(), 0);
    }

    /** Nobody counts the balls, so there is nothing to wait for. */
    @Test
    public void goesOnAtOnceWithoutASensor() {
        Collector robot = new Collector(true);
        standsBefore(robot, 4, OPEN, 0);
        boolean[] next = {false};
        robot.run(driving.teleport.collect().then(Commands.run(() -> next[0] = true)));
        until(12, () -> felt.contains("long"));
        until(0.05, () -> next[0]);
    }

    /**
     * The robot is at its launch place already. It still waits until its intake is clear. That never turns around while the robot launches, and one
     * more that gets in by then stays in the robot.
     */
    @Test
    public void launchesOnceTheIntakeIsClear() {
        Counting robot = new Counting(false);
        standsBefore(robot, 0, RIGHT, 0);
        world.simMotor("launcher").timeConstant = 2;
        robot.traffic().hasInside(3);
        holds(1);
        drive(0.5);
        SimSensor beam = world.simSensor("beam");
        beam.covered = true;
        drive(0.04);
        beam.covered = false;
        until(0.1, () -> felt.contains("long"));
        holds(0);
        pressX();
        until(1, () -> robot.intake.power() < 0);
        until(1, () -> robot.intake.power() == 0);
        drive(0.35); // now it only waits for the launcher
        pass(beam, 0.04);
        assertFalse(robot.pushes());
        for (int i = 0; i < 400 && felt.size() < 2; i++) {
            loop();
            assertEquals(0, robot.intake.power(), 0);
        }
        assertEquals("[long, long]", felt.toString());
        assertEquals(1, robot.traffic().surelyHolds());
    }

    /** This one can't launch while the intake is still in use for something else. It has turned around before the first ball flies. */
    @Test
    public void neverLaunchesWhileTheIntakeTurnsAround() {
        Counting robot = new Counting(false);
        standsBefore(robot, 0, RIGHT, 0);
        robot.traffic().hasInside(3);
        SimSensor beam = world.simSensor("beam");
        holds(1);
        drive(0.5);
        pass(beam, 0.04);
        holds(0);
        pressX();
        boolean back = false;
        for (int i = 0; i < 300 && !robot.pushes(); i++) {
            loop();
            back |= robot.intake.power() < 0;
        }
        assertTrue(back && robot.pushes());
        assertEquals(0, robot.intake.power(), 0);
    }

    /** The last one that should stay has come along, and gets in again. The intake runs until that has passed the sensor. */
    @Test
    public void pullsTheLastOneInUntilItHasPassedTheSensor() {
        Counting robot = new Counting(false);
        standsBefore(robot, 0, OPEN, 0);
        robot.traffic().hasInside(3);
        SimSensor beam = world.simSensor("beam");
        holds(1);
        drive(0.3);
        pass(beam, 0.04);
        until(1, () -> robot.intake.power() < 0);
        drive(0.1);
        pass(beam, 0.01);
        assertEquals(3, robot.traffic().surelyHolds());
        drive(0.1);
        beam.covered = true;
        drive(0.05);
        assertEquals(4, robot.traffic().surelyHolds());
        assertTrue(robot.collects());
        beam.covered = false;
        drive(0.02);
        assertEquals(0, robot.intake.power(), 0);
    }

    /** The last one that should stay comes along, but then it rolls away. The robot tries to get it back only once. */
    @Test
    public void doesNotRunAfterABallThatIsGone() {
        class Full extends Collector {
            final Sensor fourth = add(new Sensor("fourth").atBall(4));

            Full() {
                super(false);
            }
        }
        Full robot = new Full();
        standsBefore(robot, 0, OPEN, 0);
        SimSensor fourth = world.simSensor("fourth");
        fourth.covered = true;
        holds(1);
        until(2, () -> felt.contains("long"));
        until(1, () -> robot.intake.power() < 0);
        drive(0.05);
        fourth.covered = false;
        double turns = 0;
        for (int i = 0; i < 300; i++) {
            loop();
            assertFalse("after " + i + " loops", i > 2 && robot.intake.power() < 0);
            if (robot.intake.power() > 0) turns += 0.010;
        }
        assertEquals("seconds", 0.6, turns, 0.03);
    }

    /** That one is gone. Then two others get in, and when the intake turns around again, the next one comes along, too. No more than that. */
    @Test
    public void neverPushesThemAllOut() {
        Counting robot = new Counting(false);
        standsBefore(robot, 0, OPEN, 0);
        robot.traffic().hasInside(3);
        SimSensor beam = world.simSensor("beam");
        holds(1);
        drive(0.3);
        pass(beam, 0.04); // the fourth one
        until(1, () -> robot.intake.power() < 0);
        drive(0.1);
        pass(beam, 0.01); // it comes along
        assertTrue(robot.collects());
        until(1, () -> robot.intake.power() == 0);
        for (int i = 0; i < 2; i++) pass(beam, 0.04);
        until(1, () -> robot.intake.power() < 0);
        int out = 0;
        for (; out < 9 && robot.intake.power() < 0; out++) pass(beam, 0.04);
        assertEquals("the fifth one, and the one behind it", 2, out);
        drive(1.5);
        assertEquals(0, robot.intake.power(), 0);
        assertEquals(3, robot.traffic().surelyHolds());
    }

    /** A ball passes the sensor, whichever way the intake turns. */
    private void pass(SimSensor beam, double seconds) {
        beam.covered = true;
        drive(seconds);
        beam.covered = false;
        drive(0.04);
    }

    /** The team's own button for the intake counts, no matter what the robot would like to do with that. */
    @Test
    public void aButtonOfTheTeamTakesTheIntake() {
        for (int time = 0; time < 2; time++) {
            freshApp();
            Counting robot = new Counting(false);
            standsBefore(robot, 3, OPEN, 0);
            addsTheLastOnes(false);
            pad.left_stick_x = 0.3f;
            holds(1);
            until(12, () -> felt.contains("long"));
            pad.left_stick_x = 0;
            if (time == 0) until(1, () -> robot.intake.power() < 0);
            robot.run(robot.intake.spin(0.5));
            for (int i = 0; i < 200; i++) {
                loop();
                assertEquals(0.5, robot.intake.power(), 0);
            }
            robot.run(robot.intake.off());
            drive(1);
            assertEquals(0, robot.intake.power(), 0);
        }
    }

    /** Something else needs the intake while that gets clear, and doesn't say how fast it turns. So it stops, and the next trip goes as usual. */
    @Test
    public void stopsWhenSomethingElseNeedsTheIntake() {
        Counting robot = new Counting(false);
        standsBefore(robot, 3, OPEN, 0);
        addsTheLastOnes(false);
        pad.left_stick_x = 0.3f;
        holds(1);
        until(12, () -> felt.contains("long"));
        holds(0);
        pad.left_stick_x = 0;
        until(1, () -> robot.intake.power() < 0);
        robot.run(Commands.waitSeconds(0.5).needs(robot.intake));
        for (int i = 0; i < 100; i++) {
            loop();
            assertEquals(0, robot.intake.power(), 0);
        }
        pressX();
        until(12, robot::pushes);
    }

    /** Nobody could tell whether the fourth one gets out as well. So without a sensor, the intake only stops. */
    @Test
    public void onlyTurnsAroundWithASensor() {
        class Counts extends Collector implements BiobuzzRobot {
            Counts() {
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
                return feeder.in().timeout(0.35 * balls);
            }

            @Override
            public int held() {
                return world.loose.inside.size();
            }
        }
        for (int kind = 0; kind < 3; kind++) { // the last two count their balls themselves
            freshApp();
            Collector robot = kind == 0 ? new Collector(true) : new Counts();
            standsBefore(robot, 3, OPEN, 0);
            addsTheLastOnes(false);
            holds(1);
            until(12, () -> felt.contains("long"));
            if (kind == 2) world.loose.inside.add(world.loose.inside.get(0)); // one more has got in
            boolean back = false;
            for (int i = 0; i < 200; i++) {
                loop();
                back |= robot.intake.power() < 0;
            }
            assertEquals(kind == 2, back);
            assertTrue(kind == 2 ? world.loose.inside.size() <= 4 : world.loose.inside.size() == 4);
        }
    }

    /** The robot is on its way to the launch place, and its intake is clear. Only then the sensor sees one more. */
    @Test
    public void watchesItsSensorForAWhile() {
        for (double seconds : new double[] {0.9, 3}) {
            freshApp();
            Counting robot = new Counting(false);
            standsBefore(robot, 3, OPEN, 0);
            addsTheLastOnes(false);
            pad.left_stick_x = 0.3f;
            holds(1);
            until(12, () -> felt.contains("long"));
            pad.left_stick_x = 0;
            drive(seconds);
            assertEquals(0, robot.intake.power(), 0);
            SimSensor beam = world.simSensor("beam");
            beam.covered = true;
            boolean back = false;
            for (int i = 0; i < 100; i++) {
                loop();
                back |= robot.intake.power() < 0;
                if (back) beam.covered = false;
            }
            assertEquals("after " + seconds + " s", seconds < 1, back);
            assertEquals(back ? 4 : 5, robot.traffic().surelyHolds());
        }
    }

    /** If nobody has seen a fifth one, the intake turns around for a moment. Otherwise it does that until the fifth one is out. */
    @Test
    public void turnsAroundForAMoment() {
        for (int balls = 4; balls < 6; balls++) {
            freshApp();
            Counting robot = new Counting(false);
            standsBefore(robot, 0, OPEN, 0);
            robot.traffic().hasInside(3);
            holds(1);
            drive(0.5);
            SimSensor beam = world.simSensor("beam");
            for (int i = 3; i < balls; i++) {
                beam.covered = true;
                drive(0.04);
                beam.covered = false;
                drive(0.04);
            }
            assertEquals("[long]", felt.toString());
            assertEquals(balls, robot.traffic().surelyHolds());
            until(1, () -> robot.intake.power() < 0);
            double began = world.sim.seconds();
            beam.covered = balls == 5;
            drive(0.04);
            beam.covered = false;
            until(1, () -> robot.intake.power() == 0);
            assertEquals("seconds with " + balls, balls == 4 ? 0.3 : 0.15, world.sim.seconds() - began, 0.03);
            drive(1);
            assertEquals(0, robot.intake.power(), 0);
            assertEquals(4, robot.traffic().surelyHolds());
        }
    }

    /** The last two hang together, so they come in and go out together. After three times, the robot gives up. */
    @Test
    public void triesToGetRidOfTheFifthOneOnlyThreeTimes() {
        Counting robot = new Counting(false);
        standsBefore(robot, 0, OPEN, 0);
        robot.traffic().hasInside(3);
        holds(1);
        int times = 0;
        double before = 1, turns = 0, way = 0; // the intake has moved them on by so many balls
        for (int i = 0; i < 600; i++) {
            loop();
            double power = robot.intake.power();
            turns += (power - turns) * 0.010 / 0.100; // a heavy intake turns on for a while
            way = Math.max(0, Math.min(2, way + turns * 0.010 / 0.100));
            world.simSensor("beam").covered = way % 1 > 0.2 && way % 1 < 0.8;
            if (power < 0 && before >= 0) times++;
            before = power;
            if (i == 100) holds(0); // it goes on with that although the driver has let go
        }
        assertEquals("times that it has turned its intake around", 3, times);
        assertEquals(0, robot.intake.power(), 0);
        assertEquals("[long]", felt.toString());
    }

    /** Something hangs in front of the sensor of a fifth ball. Then it is of no use to turn the intake around for long. */
    @Test
    public void givesUpWhenTheSensorStillSeesAFifthOne() {
        class Fifth extends Collector {
            final Sensor fifth = add(new Sensor("fifth").atBall(5));

            Fifth() {
                super(false);
            }
        }
        Fifth robot = new Fifth();
        standsBefore(robot, 0, OPEN, 0);
        holds(1);
        drive(0.3);
        assertTrue(robot.collects());
        world.simSensor("fifth").covered = true;
        double back = 0;
        for (int i = 0; i < 400; i++) {
            loop();
            if (robot.intake.power() < 0) back += 0.010;
        }
        assertEquals("seconds", 0.6, back, 0.1);
        assertEquals(0, robot.intake.power(), 0);
        assertEquals("[long]", felt.toString());
    }

    /** A ball may have passed the sensor twice, or somebody has taken one out. So whoever insists on it gets one more, and keeps that. */
    @Test
    public void aSensorThatBallsPassMayMiscount() {
        Counting robot = new Counting(true);
        standsBefore(robot, 3, OPEN, 0);
        addsTheLastOnes(false);
        picksUp(4);
        drive(0.4); // the last one has come along, and has got in again
        holds(1);
        drive(0.5);
        assertFalse(isBusy() || robot.collects());
        assertTrue(driving.teleport.status(), driving.teleport.status().contains("4 balls, and more are not allowed. Press again if it miscounted."));
        holds(0);
        drive(0.1);
        holds(1);
        until(6, () -> felt.contains("long"));
        drive(1);
        assertEquals(5, world.loose.inside.size());
        assertEquals(5, robot.ballsInside().size());
    }

    /** The cable of the sensor is loose. After three balls, the robot goes by its camera, and later the drivers hear which cable that is. */
    @Test
    public void aLooseSensorDoesNotKeepItFromCounting() {
        Counting robot = new Counting(true);
        standsBefore(robot, 3, OPEN, 0);
        addsTheLastOnes(false);
        world.simSensor("beam").unplugged = true;
        for (int round = 1; round <= 2; round++) {
            holds(1);
            until(12, () -> felt.contains("long"));
            assertTrue("round " + round + ": " + driving.teleport.status(), driving.teleport.status().contains("Balls: 4 in the robot"));
            assertEquals(4, world.loose.inside.size());
            holds(0);
            drive(1.1);
            boolean said = robot.beam.problem() != null;
            assertEquals("after 8 balls, but not after 4", round == 2, said);
            if (said) assertTrue(robot.beam.problem(), robot.beam.problem().startsWith("beam has not seen the last balls that got in."));
            if (round == 2) break;
            robot.emptied();
            world.loose.inside.clear();
            felt.clear();
            for (int i = 0; i < 5; i++) world.loose.add(Biobuzz.POLLEN, robot.drive.pose().x + 24 + 8 * i, robot.drive.pose().y);
            drive(0.5);
        }
    }

    /** One that lies in front of a sensor is there for sure. */
    @Test
    public void aSensorAtTheFourthPlaceDoesNotMiscount() {
        class Full extends Collector {
            final Sensor fourth = add(new Sensor("fourth").atBall(4));

            Full() {
                super(true);
            }
        }
        Full robot = new Full();
        standsBefore(robot, 3, OPEN, 0);
        addsTheLastOnes(false);
        picksUp(4);
        drive(1);
        assertTrue("it is at its place again after the intake has turned back for a moment", robot.fourth.sees());
        for (int times = 1; times < 4; times++) {
            holds(1);
            drive(0.5);
            assertFalse(isBusy() || robot.collects());
            assertTrue(driving.teleport.status(), driving.teleport.status().endsWith("The robot has 4 balls, and more are not allowed."));
            holds(0);
            drive(0.1);
        }
        assertEquals(1, world.loose.all.size());
        // Somebody takes two of them out by hand. So there is room for more.
        world.loose.inside.remove(3);
        world.loose.inside.remove(2);
        drive(1.5);
        holds(1);
        drive(0.1);
        assertTrue(robot.collects());
    }

    /** At the end of the autonomous, two balls were still in the robot. */
    @Test
    public void knowsWhatTheAutonomousHasLeft() {
        for (int seconds : new int[] {0, 1000, -1}) {
            freshApp();
            Collector auto = new Collector(true);
            auto.connect(world);
            if (seconds >= 0) auto.traffic().takesBallsWhen(auto::collects); // otherwise its program doesn't care about them, and may not say more
            auto.started(true);
            auto.traffic().hasInside(2);
            auto.close();
            SimHardware pretended = new SimHardware(new SimConfig(), 5);
            pretended.remembers = false;
            Collector practices = new Collector(true); // this one only stands in for the robot
            practices.connect(pretended);
            practices.traffic().takesBallsWhen(practices::collects);
            practices.started(true);
            practices.traffic().hasInside(3);
            practices.close();
            Collector next = new Collector(true);
            next.connect(world);
            next.traffic().takesBallsWhen(next::collects);
            next.resume(seconds <= 0 ? 180 : -1);
            assertEquals("that was " + seconds + " s ago", seconds == 0 ? 2 : 0, next.ballsInside().size());
            next.started(false);
            next.close();
            LodestarRobot later = new Collector(true);
            later.connect(world);
            later.resume(180);
            assertEquals("the program after that knows nothing about them", 0, later.ballsInside().size());
            later.close();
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

    /** The sensor has counted two. So the robot launches two, and if the HIVE tips in between, it takes the second one to the other opening. */
    @Test
    public void launchesAsManyAsTheSensorHasCounted() {
        for (int tips = 0; tips < 2; tips++) {
            freshApp();
            Counting robot = new Counting(true);
            standsBefore(robot, 2, OPEN, 2);
            world.simMotor("launcher").timeConstant = 1;
            picksUp(2);
            assertEquals(2, robot.traffic().surelyHolds());
            pressB();
            until(12, robot::pushes);
            double pushes = 0;
            if (tips == 1) {
                drive(0.4);
                pressLeft();
            }
            for (int i = 0; i < 1200 && isBusy(); i++) {
                if (robot.pushes()) pushes += 0.010;
                loop();
            }
            assertInFront(tips == 0 ? RIGHT : LEFT);
            assertEquals("seconds", tips == 0 ? 0.7 : 0.35, pushes, 0.1);
            assertTrue("" + world.loose.inside.size(), world.loose.inside.isEmpty() && robot.ballsInside().isEmpty());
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
        for (int i = 0; i < 4; i++) world.loose.add(Biobuzz.POLLEN, 44 + (i % 2 == 0 ? 2 : -2), 27 + 7 * i);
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
        for (int side : new int[] {-1, 1}) world.loose.add(Biobuzz.POLLEN, OPEN.x + 65, OPEN.y + 11 + 6 * side); // not on its way to the opening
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
        world.loose.intake.each = 0.35;
        robot.run(robot.intake.out().timeout(0.8));
        drive(0.2);
        assertEquals("the first one needs a moment", 3, robot.ballsInside().size());
        drive(1);
        assertEquals(1, robot.ballsInside().size());
        drive(1);
        assertFalse("a camera sees at least one of them again", robot.seenBalls().isEmpty());
        assertEquals("but that doesn't count twice", 1, robot.ballsInside().size());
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
                assertInFront(driving.teleport.launchPlace());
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
            assertInFront(RIGHT);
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
        assertInFront(driving.teleport.launchPlace());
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
                assertInFront(driving.teleport.launchPlace());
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
            // One turns up right on its way. It is so far away from the last one that this can't have rolled there.
            there = follower.path().poseAt((follower.distanceAlongPath() + 42) / follower.path().length());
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
        assertInFront(RIGHT);
        press2(true);
        assertTrue(driving.teleport.status(), driving.teleport.status().contains("no Flywheel"));
        assertFalse(driving.teleport.status(), driving.teleport.status().contains("RPM"));
    }
}
