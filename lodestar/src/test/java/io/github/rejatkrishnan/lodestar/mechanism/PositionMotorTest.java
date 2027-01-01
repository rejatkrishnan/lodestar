package io.github.rejatkrishnan.lodestar.mechanism;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.dashboard.View;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.sim.SimMotor;
import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;
import java.util.Random;
import org.junit.Before;
import org.junit.Test;

/** Tuned lifts, arms and turrets in programs that change their mind, and with people and game pieces in the way. */
public class PositionMotorTest {
    /** Ticks in one inch and in one degree. */
    private static final double INCH = 50, DEGREE = 8;

    /** The highest place of the lift, in inches. */
    private static final double TOP = 26;

    private static final class Robot extends LodestarRobot {
        final PositionMotor lift = add(PositionMotor.lift("lift"));
        final PositionMotor arm = add(PositionMotor.arm("arm"));
        final PositionMotor turret = add(PositionMotor.turret("turret"));

        Robot() {
            motors("a", "b", "c", "d");
            pinpoint("p", OdometryPod.GOBILDA_4_BAR);
            hideDashboard();
        }
    }

    private final Random uneven = new Random(3);
    private SimHardware hardware;
    private Robot robot;
    private SimMotor lift, arm, turret;

    @Before
    public void build() {
        build(new String[0]);
    }

    private void build(String... missing) {
        PositionMotor.forgetAll();
        hardware = new SimHardware(new SimConfig(), 1);
        hardware.motor("lift");
        lift = hardware.simMotor("lift");
        lift.lowestTicks = 0;
        lift.highestTicks = TOP * INCH;
        lift.pull = 0.12;
        lift.friction = 0.05;
        lift.delay = 0.02;
        hardware.motor("arm");
        arm = hardware.simMotor("arm");
        arm.turnsLikeAnArm(DEGREE, 0);
        arm.lowestTicks = -40 * DEGREE;
        arm.highestTicks = 120 * DEGREE;
        arm.pull = 0.2;
        arm.friction = 0.04;
        arm.timeConstant = 0.12;
        hardware.motor("turret");
        turret = hardware.simMotor("turret");
        turret.lowestTicks = -170 * DEGREE;
        turret.highestTicks = 170 * DEGREE;
        turret.friction = 0.06;
        connectTuned(missing);
    }

    private void connectTuned(String... missing) {
        hardware.saveCalibration(RobotCalibration.untuned()
                .withMechanism("lift", numbers(lift, INCH, missing))
                .withMechanism("arm", numbers(arm, DEGREE, missing))
                .withMechanism("turret", numbers(turret, DEGREE, missing)));
        robot = new Robot();
        robot.connect(hardware);
    }

    /** What the tuner finds for this motor. */
    private static Map<String, Double> numbers(SimMotor m, double unit, String... missing) {
        double free = m.freeSpeed / unit, delay = m.delay + 0.002;
        Map<String, Double> n = new LinkedHashMap<>();
        n.put("reversed", 0.0);
        n.put("flip0", 0.0);
        n.put("ticksPerUnit", unit);
        n.put("start", 0.0);
        n.put("low", m.lowestTicks / unit);
        n.put("high", m.highestTicks / unit);
        n.put("topSpeed", 0.7 * free);
        n.put("acceleration", 0.35 * free / m.timeConstant);
        n.put("kS", 12 * m.friction);
        n.put("kG", 12 * m.pull);
        n.put("tilt", 0.0);
        n.put("kV", 12 / free);
        n.put("kA", 12 / free * m.timeConstant);
        n.put("loss", m.gearLoss);
        n.put("delay", delay);
        n.put("rate", PositionMotor.rateFor(delay));
        for (String each : missing) n.remove(each);
        return n;
    }

    /** Each loop takes a different time, as on a real hub. */
    private void loopOnce() {
        robot.loop();
        hardware.advance(0.001 * (6 + uneven.nextInt(9)));
    }

    private void loops(int count) {
        for (int i = 0; i < count; i++) loopOnce();
    }

    private double height() {
        return lift.truePosition() / INCH;
    }

    private double angle() {
        return arm.truePosition() / DEGREE;
    }

    /** @return the seconds it took */
    private double finish(Command command) {
        double began = hardware.sim.seconds();
        robot.run(command);
        while (robot.scheduler().isRunning(command)) {
            loopOnce();
            assertTrue("it never gets there", hardware.sim.seconds() - began < 5);
        }
        return hardware.sim.seconds() - began;
    }

    @Test
    public void flyingPastDoesNotCountAsThere() {
        for (double goal = 8; goal < 12; goal += 0.5) {
            build();
            robot.run(robot.lift.to(24));
            while (robot.lift.position() < 8) loopOnce();
            finish(robot.lift.to(goal));
            for (int i = 0; i < 60; i++) {
                assertEquals("sent back to " + goal, goal, height(), 0.55);
                loopOnce();
            }
        }
    }

    /** Time passes, and the team's code does something else meanwhile. */
    private void sleep(double seconds) {
        for (int i = 0; i < Math.round(seconds / 0.010); i++) {
            hardware.advance(0.010);
            robot.goOnAlone(true);
        }
    }

    @Test
    public void goOnWhileTheCodeSleeps() {
        for (int before = 3; before < 90; before += 6) {
            build();
            robot.started(true);
            robot.run(robot.lift.to(20));
            robot.run(robot.arm.to(60));
            robot.run(robot.turret.to(-120));
            loops(before);
            sleep(2.5);
            String when = "slept after " + before + " loops";
            assertEquals(when, 20, height(), 0.5);
            assertEquals(when, 60, angle(), 2);
            assertEquals(when, -120, turret.truePosition() / DEGREE, 1.5);
            assertTrue(when + ": " + robot.problems(), robot.problems().isEmpty());
        }
    }

    /** Then nobody looks at the stick. It may say anything by now. */
    @Test
    public void stopWhenTheCodeSleepsWhileADriverMovesThem() {
        build();
        robot.started(true);
        robot.run(robot.lift.manual(() -> 0.3));
        double[] angle = {0};
        robot.run(robot.arm.follow(() -> angle[0] += 0.5));
        loops(40);
        sleep(0.8);
        double lift = height(), arm = angle();
        assertTrue(lift + " in", lift > 3 && lift < 25);
        assertTrue(arm + " degrees, " + angle[0] + " wanted", arm > 10 && arm < 60);
        sleep(1);
        assertEquals(lift, height(), 0.3);
        assertEquals(arm, angle(), 2);
        loops(50);
        assertTrue(lift + " in, then " + height(), height() > lift + 2); // the stick is still out
        assertEquals(angle[0], angle(), 5);
    }

    /** In one program the stick always moves them, in the other only while a button is held. */
    @Test
    public void stayWhereTheyStopWhenTheStickIsLetGo() {
        for (boolean button : new boolean[] {false, true}) {
            build();
            for (double push : new double[] {1, -0.7, 0.4}) {
                double[] stick = {push};
                Command lifts = robot.lift.manual(() -> stick[0]), turns = robot.arm.manual(() -> stick[0]);
                robot.run(lifts);
                robot.run(turns);
                loops(35);
                double rests = robot.lift.goal();
                stick[0] = 0.02; // it doesn't rest exactly in the middle
                if (button) {
                    robot.scheduler().cancel(lifts);
                    robot.scheduler().cancel(turns);
                }
                double way = Math.signum(push), highest = -99, farthest = -99;
                for (int i = 0; i < 150; i++) {
                    loopOnce();
                    highest = Math.max(highest, way * height());
                    farthest = Math.max(farthest, way * angle());
                }
                String when = "after " + push + (button ? " with a button" : "");
                assertEquals("the lift springs back " + when, highest, way * height(), 0.12);
                assertEquals("the lift showed another goal " + when, rests, height(), 0.7);
                assertEquals("the arm springs back " + when, farthest, way * angle(), 0.8);
            }
        }
    }

    @Test
    public void slowsDownBeforeItsEndsWhenDrivenByHand() {
        double free = lift.freeSpeed / INCH;
        for (double stick : new double[] {1, -1}) {
            robot.run(robot.lift.manual(() -> stick));
            double fastest = 0, last = 0, end = stick > 0 ? TOP : 0;
            for (int i = 0; i < 200; i++) {
                if (Math.abs(end - height()) > 0.02) last = Math.abs(lift.trueSpeed()) / INCH;
                fastest = Math.max(fastest, last);
                loopOnce();
            }
            assertEquals(end, height(), 0.3);
            assertTrue("stick " + stick + ", it is slow: " + fastest + " of " + free, fastest > 0.6 * free);
            assertTrue("stick " + stick + ", it hits its end with " + last, last < 0.25 * free);
        }
    }

    /** Such as a turret that aims at a goal while the robot drives. */
    @Test
    public void movesAlongWithItsGoal() {
        robot.run(robot.turret.follow(() -> 60 * Math.sin(2 * hardware.clock().seconds())));
        loops(100);
        double worst = 0;
        for (int i = 0; i < 400; i++) {
            loopOnce();
            double goal = 60 * Math.sin(2 * hardware.sim.seconds());
            worst = Math.max(worst, Math.abs(turret.truePosition() / DEGREE - goal));
        }
        assertTrue("up to " + worst + " degrees behind", worst < 1.5);
    }

    /**
     * What it points at goes all around the robot, twice. At its end, a turret waits until it can go on from the other side. One that can turn
     * further goes on for longer.
     */
    @Test
    public void aTurretGoesOnFromTheOtherSide() {
        for (int way = -1; way <= 1; way += 2) {
            for (double end : new double[] {170, 250}) {
                build();
                turret.lowestTicks = -end * DEGREE;
                turret.highestTicks = end * DEGREE;
                connectTuned();
                double[] goal = {0};
                robot.run(robot.turret.follow(() -> Math.IEEEremainder(goal[0], 360)));
                double last = 0, furthest = 0, off = 0;
                int swings = 0;
                for (int i = 0; i < 6000; i++) {
                    goal[0] += way * 0.12;
                    loopOnce();
                    double is = way * turret.truePosition() / DEGREE;
                    if (last > 0 && is <= 0) swings++;
                    last = is;
                    furthest = Math.max(furthest, is);
                    if (Math.abs(Math.IEEEremainder(way * goal[0] - is, 360)) > 2) off++;
                }
                assertEquals("times that it goes back, with its end at " + end, 2, swings);
                assertEquals("it goes on as far as it can", end, furthest, 1);
                assertTrue("it doesn't point there " + off / 60 + "% of the time", off / 6000 < (end == 170 ? 0.12 : 0.06));
            }
        }
    }

    /** What it points at goes past its end, stays out of its reach, and comes back. Meanwhile the turret waits there. */
    @Test
    public void aTurretWaitsAtItsEnd() {
        turret.lowestTicks = -120 * DEGREE;
        turret.highestTicks = 120 * DEGREE;
        connectTuned();
        double[] goal = {0};
        robot.run(robot.turret.follow(() -> Math.IEEEremainder(goal[0], 360)));
        double lowest = 0, highest = 0;
        for (int i = 0; i < 4000; i++) {
            goal[0] += i < 2000 ? 0.11 : -0.11; // to 220 degrees and back
            loopOnce();
            lowest = Math.min(lowest, turret.truePosition() / DEGREE);
            highest = Math.max(highest, turret.truePosition() / DEGREE);
        }
        assertEquals(120, highest, 1);
        assertEquals("it doesn't swing to its other end", 0, lowest, 1);
        assertEquals("it points there again", 0, turret.truePosition() / DEGREE, 1);
    }

    /** After a whole turn, a turret points the same way. An arm is somewhere else. */
    @Test
    public void onlyATurretGoesTheShorterWay() {
        for (SimMotor each : new SimMotor[] {turret, arm}) {
            each.lowestTicks = -250 * DEGREE;
            each.highestTicks = 300 * DEGREE;
            each.pull = 0;
        }
        connectTuned();
        robot.run(robot.turret.to(-100).with(robot.arm.to(-100)));
        loops(300);
        robot.run(robot.turret.follow(() -> 200));
        robot.run(robot.arm.follow(() -> 200));
        loops(300);
        assertEquals("the turret", -160, turret.truePosition() / DEGREE, 2);
        assertEquals("the arm", 200, arm.truePosition() / DEGREE, 2);
    }

    @Test
    public void waitsForWhatBlocksItAndDoesNotJump() {
        lift.highestTicks = 8 * INCH;
        Command up = robot.lift.to(20);
        robot.run(up);
        loops(120);
        assertEquals(8, height(), 0.1);
        assertTrue(robot.scheduler().isRunning(up));
        lift.highestTicks = TOP * INCH;
        double fastest = 0, highest = 0, plan = robot.lift.topSpeed();
        for (int i = 0; i < 150; i++) {
            loopOnce();
            fastest = Math.max(fastest, lift.trueSpeed() / INCH);
            highest = Math.max(highest, height());
        }
        assertTrue("it jumped with " + fastest + ", planned " + plan, fastest < 1.1 * plan);
        assertEquals(20, highest, 0.5);
        assertEquals(20, height(), 0.2);
        assertFalse(robot.scheduler().isRunning(up));
    }

    /** The motor's power, from -1 to 1. */
    private static double power(PositionMotor m) {
        View view = new View();
        m.view(view);
        return view.power;
    }

    /** An autonomous must not wait for it forever, and a motor that pushes with all of its power for long gets too hot. */
    @Test
    public void givesUpOnWhatBlocksItForLong() {
        lift.highestTicks = 8 * INCH;
        assertEquals("seconds", 2, finish(robot.lift.to(20)), 0.4);
        assertTrue(robot.lift.isBlocked());
        assertFalse(robot.lift.atGoal());
        for (int i = 0; i < 200; i++) {
            loopOnce();
            assertTrue("it still pushes with " + power(robot.lift), power(robot.lift) < 0.55);
        }
        lift.highestTicks = TOP * INCH;
        loops(200);
        assertEquals("once the way is free", 20, height(), 0.2);
        assertFalse(robot.lift.isBlocked());
    }

    /** Real stops, belts and gears give way a little. So when it pushes with less, it comes back a bit. That is no load that is too heavy. */
    @Test
    public void givesUpOnWhatGivesWayALittle() {
        for (double share : new double[] {0.01, 0.02, 0.05}) {
            build();
            lift.highestTicks = 8 * INCH;
            lift.gives = share * TOP * INCH;
            turret.highestTicks = 30 * DEGREE;
            turret.gives = share * 340 * DEGREE;
            robot.run(robot.lift.to(20));
            robot.run(robot.turret.to(100));
            loops(100);
            assertTrue("with " + power(robot.lift) + " and " + power(robot.turret), power(robot.lift) > 0.9 && power(robot.turret) > 0.9);
            loops(120);
            for (int i = 0; i < 300; i++) {
                loopOnce();
                assertTrue(share + ": the lift still pushes with " + power(robot.lift), power(robot.lift) < 0.55);
                assertTrue(share + ": the turret still pushes with " + power(robot.turret), power(robot.turret) < 0.45);
            }
            lift.highestTicks = TOP * INCH;
            turret.highestTicks = 170 * DEGREE;
            loops(250);
            assertEquals("once the way is free", 20, height(), 0.2);
            assertEquals("once the way is free", 100, turret.truePosition() / DEGREE, 1.5);
        }
    }

    @Test
    public void triesAgainWithANewCommand() {
        lift.highestTicks = 8 * INCH;
        finish(robot.lift.to(20));
        loops(200);
        robot.run(robot.lift.to(20));
        loops(50);
        assertTrue("with " + power(robot.lift), power(robot.lift) > 0.9);
        assertEquals("seconds", 1.5, finish(robot.lift.to(20)), 0.4);
        assertEquals("seconds", 0.4, finish(robot.lift.to(3)), 0.2);
        assertEquals(3, height(), 0.5);
    }

    /** A firm controller already gives all of its power when it is off by less than the tolerance. */
    @Test
    public void aFirmArmGivesUpAsWell() {
        arm.timeConstant = 0.4;
        arm.delay = 0.003;
        connectTuned();
        arm.highestTicks = 30 * DEGREE;
        assertEquals("seconds", 2.3, finish(robot.arm.to(80)), 0.6);
        assertTrue(robot.arm.isBlocked());
        loops(50);
        assertTrue("with " + power(robot.arm), power(robot.arm) < 0.6);
    }

    /** At the end of a match a robot may pull itself up with its lift. It must not fall down because it cannot get any higher. */
    @Test
    public void holdsUpWhatNeedsAllOfItsPower() {
        lift.pull = 0.75;
        lift.highestTicks = 6 * INCH;
        finish(robot.lift.to(8));
        double lowest = 99;
        for (int i = 0; i < 900; i++) {
            loopOnce();
            lowest = Math.min(lowest, height());
        }
        assertTrue("it sank to " + lowest, lowest > 5.6);
    }

    /** The driver has let go, so it should no longer push. */
    @Test
    public void doesNotPushOnWhenTheDriverLetsGo() {
        double[] stick = {1};
        lift.highestTicks = 8 * INCH;
        robot.run(robot.lift.manual(() -> stick[0]));
        loops(100);
        assertTrue(power(robot.lift) > 0.9);
        stick[0] = 0;
        loops(30);
        assertEquals(0.12, power(robot.lift), 0.06);
        lift.highestTicks = TOP * INCH;
        loops(100);
        assertEquals("nothing holds it any more", 8, height(), 0.3);
    }

    // ---- Encoders that say something else than what happens --------------------------------------------------

    /** Its cable is off, or comes off on the way. It still gets there, because it knows what its motor does. */
    @Test
    public void goesOnWithoutAnEncoder() {
        for (int i = 0; i < 6; i++) {
            build();
            robot.started(true);
            SimMotor broken = i < 2 ? lift : i < 4 ? arm : turret;
            PositionMotor it = i < 2 ? robot.lift : i < 4 ? robot.arm : robot.turret;
            double unit = i < 2 ? INCH : DEGREE, goal = i < 2 ? 18 : i < 4 ? 70 : -90, close = i < 2 ? 1 : 5;
            broken.encoderOff = i % 2 == 0;
            Command go = it.to(goal);
            robot.run(go);
            loops(25);
            broken.encoderOff = true;
            for (int loop = 0; loop < 300; loop++) {
                loopOnce();
                if (loop > 100) assertEquals(it.name(), goal, broken.truePosition() / unit, close);
            }
            assertFalse("it still waits", robot.scheduler().isRunning(go));
            String problem = it.problem();
            assertTrue(problem, problem.startsWith(it.name() + "'s encoder does not count. Check its cable."));
            assertEquals(1, robot.problems().size());
            assertTrue(robot.problems().contains(problem));
            finish(it.to(goal / 3));
            loops(50);
            assertEquals("on its way back", goal / 3, broken.truePosition() / unit, 1.5 * close);
        }
    }

    /** With every move it knows less about where the lift is. At some point only the driver can see that, and an autonomous goes on. */
    @Test
    public void onlyTheStickMovesItWhenItIsLost() {
        for (boolean tuned : new boolean[] {true, false}) {
            build();
            if (!tuned) {
                hardware.saveCalibration(RobotCalibration.untuned());
                connectUntuned();
            }
            lift.encoderOff = true;
            int moves = movesUntilItIsLost();
            assertTrue(moves + " moves", tuned ? moves > 2 && moves < 8 : moves < 2);
            assertTrue("it no longer waits", finish(robot.lift.to(15)) < 0.02);
            lift.moveTo(10 * INCH);
            loops(50);
            assertEquals("it stays there", 10, height(), 0.5);
            double[] stick = {0.4};
            robot.run(robot.lift.manual(() -> stick[0]));
            loops(50);
            assertTrue(height() > 12);
            stick[0] = -0.4;
            loops(100);
            assertTrue(height() < 9);
            stick[0] = 0;
            loops(20);
            double here = height();
            loops(100);
            assertEquals(here, height(), 0.3);
            lift.encoderOff = false;
            stick[0] = 0.4;
            loops(50);
            assertTrue("it counts again, but nobody knows from where on", robot.lift.problem().contains("only the stick moves it"));
        }
    }

    private int movesUntilItIsLost() {
        int moves = 0;
        while (robot.lift.problem() == null || !robot.lift.problem().contains("only the stick moves it")) {
            assertTrue("it still believes that it knows", moves < 20);
            finish(robot.lift.to(moves++ % 2 == 0 ? 20 : 4));
            loops(20);
        }
        return moves;
    }

    /** What autonomous has lost, driver control doesn't know either. */
    @Test
    public void driverControlKnowsHowLostItIs() {
        lift.encoderOff = true;
        int all = movesUntilItIsLost();
        build();
        lift.encoderOff = true;
        for (int i = 1; i < all; i++) {
            finish(robot.lift.to(i % 2 == 1 ? 20 : 4));
            loops(20);
        }
        nextProgram(1);
        robot.resume(180);
        int left = movesUntilItIsLost();
        assertTrue(left + " more moves after " + all, left < 3 && all > 4);
    }

    /** It has missed some inches when it counts again. */
    @Test
    public void makesUpForWhatALooseCableMissed() {
        robot.run(robot.lift.to(20));
        while (height() < 6) loopOnce();
        lift.encoderOff = true;
        while (height() < 14) loopOnce();
        lift.encoderOff = false;
        loops(100);
        assertEquals(20, height(), 0.8);
        assertEquals(20, robot.lift.position(), 0.1);
        assertEquals("lift's encoder did not count for a moment. Check its cable.", robot.lift.problem());
        finish(robot.lift.to(5));
        assertEquals(5, height(), 1);
    }

    /** The driver holds the stick when the cable comes off. */
    @Test
    public void theStickMovesItWithoutItsEncoder() {
        double[] stick = {0.6};
        robot.run(robot.lift.manual(() -> stick[0]));
        while (height() < 6) loopOnce();
        lift.encoderOff = true;
        loops(25);
        assertTrue(robot.lift.problem().startsWith("lift's encoder does not count."));
        double before = height();
        assertTrue(before > 9);
        stick[0] = 0;
        loops(30);
        double here = height();
        loops(100);
        assertEquals("it stays there", here, height(), 0.5);
        stick[0] = -0.5;
        loops(40);
        assertTrue(height() < here - 3);
    }

    /** An encoder that stands still because the mechanism does is all right. Small motors draw less, and their encoders count slower. */
    @Test
    public void doesNotBlameTheEncoderForAnObstacle() {
        for (boolean small : new boolean[] {false, true}) {
            build();
            if (small) {
                lift.freeSpeed = 600;
                lift.stalledAmps = 4.4;
                robot.close();
                connectTuned();
            }
            lift.highestTicks = 10 * INCH;
            finish(robot.lift.to(20));
            assertTrue(robot.lift.isBlocked());
            assertEquals(10, robot.lift.position(), 0.1);
            finish(robot.lift.to(4));
            robot.run(robot.lift.manual(() -> 1));
            loops(300);
            assertNull(robot.lift.problem());
            assertEquals(10, robot.lift.position(), 0.1);
        }
    }

    /** Then its encoder stands still as well, but nothing is wrong with that. */
    @Test
    public void saysWhenItsMotorGetsNoPower() {
        for (boolean atInit : new boolean[] {true, false}) {
            build();
            lift.powerOff = arm.powerOff = turret.powerOff = atInit;
            Command up = robot.lift.to(18);
            robot.run(up);
            robot.run(robot.arm.to(70));
            robot.run(robot.turret.to(-90));
            if (!atInit) {
                loops(20);
                lift.powerOff = arm.powerOff = turret.powerOff = true;
            }
            loops(250);
            assertFalse("it still waits", robot.scheduler().isRunning(up));
            for (PositionMotor each : new PositionMotor[] {robot.lift, robot.arm, robot.turret}) {
                assertEquals(each.name() + "'s motor gets no power. Check its cable.", each.problem());
            }
            assertEquals(height(), robot.lift.position(), 0.1);
            assertEquals(angle(), robot.arm.position(), 0.5);
            assertEquals(turret.truePosition() / DEGREE, robot.turret.position(), 0.5);
            // Somebody plugs them in again.
            lift.powerOff = arm.powerOff = turret.powerOff = false;
            finish(robot.lift.to(12));
            finish(robot.arm.to(40));
            finish(robot.turret.to(-30));
            assertEquals(12, height(), 0.6);
            assertEquals(40, angle(), 2.1);
            assertEquals(-30, turret.truePosition() / DEGREE, 1.6);
            for (PositionMotor each : new PositionMotor[] {robot.lift, robot.arm, robot.turret}) {
                assertEquals(each.name() + "'s motor got no power for a moment. Check its cable.", each.problem());
            }
        }
    }

    /** Its hub was without power, so the lift has sunk and the arm has fallen, and nobody has counted how far. */
    @Test
    public void knowWhereTheyAreAfterTheirHubHadNoPower() {
        Random random = new Random(8);
        double[] off = new double[3];
        int days = 24, unsure = 0;
        for (int day = 0; day < days; day++) {
            build();
            plugIntoOneHub();
            Command[] moves = {robot.lift.to(4 + 20 * random.nextDouble()), robot.arm.to(-30 + 130 * random.nextDouble()),
                    robot.turret.to(150 - 300 * random.nextDouble())};
            for (Command each : moves) robot.run(each);
            loops(15 + random.nextInt(100));
            hardware.expansionHub.losePower(0.05 + 0.6 * random.nextDouble());
            loops(150);
            assertEquals(robot.problems().toString(), 1, robot.problems().stream().filter(each -> each.startsWith("Expansion Hub 2 had no power")).count());
            off[0] = Math.max(off[0], Math.abs(height() - robot.lift.position()) / TOP);
            off[1] = Math.max(off[1], Math.abs(angle() - robot.arm.position()) / 160);
            off[2] = Math.max(off[2], Math.abs(turret.truePosition() / DEGREE - robot.turret.position()) / 340);
            for (Command each : moves) assertFalse(robot.scheduler().isRunning(each));
            if (robot.lift.problem() == null) continue;
            unsure++;
            // As soon as the lift has been all the way down, it is sure again.
            assertTrue(robot.lift.problem(), robot.lift.problem().matches("lift's place may be off by up to [0-9.]+, because its hub had no"
                    + " power for a moment. Send it to 0 once, and Lodestar knows it again."));
            assertTrue(robot.problems().contains(robot.lift.problem()));
            finish(robot.lift.to(0));
            loops(30);
            assertNull(robot.lift.problem());
            assertFalse(robot.problems().toString(), robot.problems().toString().contains("lift's place"));
            finish(robot.lift.to(12));
            assertEquals(12, height(), 0.3);
        }
        System.out.printf(Locale.US, "After a power cut a lift is off by up to %.1f%% of its range, an arm by %.1f%%, a turret by %.1f%%. %d of"
                + " %d lifts are not sure%n", 100 * off[0], 100 * off[1], 100 * off[2], unsure, days);
        assertTrue(off[0] < 0.05 && off[1] < 0.05 && off[2] < 0.03);
        assertTrue(unsure > 0 && unsure < days / 2);
    }

    /** Then they still find out on their way how heavy they are. */
    @Test
    public void knowAboutWhereTheyAreWhenNobodyHasTunedThem() {
        Random random = new Random(4);
        int days = 24, unsure = 0;
        double most = 0;
        for (int day = 0; day < days; day++) {
            build();
            lift.pull = 0.02 + 0.3 * random.nextDouble();
            lift.friction = 0.02 + 0.08 * random.nextDouble();
            hardware.saveCalibration(RobotCalibration.untuned());
            hardware.expansionHub.plugIn("lift");
            connectUnweighed();
            robot.started(false);
            finish(robot.lift.to(8 + 16 * random.nextDouble()));
            finish(robot.lift.to(2 + 6 * random.nextDouble()));
            robot.run(robot.lift.to(16 + 8 * random.nextDouble()));
            loops(15 + random.nextInt(60));
            hardware.expansionHub.losePower(0.05 + 0.6 * random.nextDouble());
            loops(60);
            double off = Math.abs(height() - robot.lift.position());
            if (robot.lift.problem() == null) most = Math.max(most, off);
            else unsure++;
            if (off > 0.08 * TOP) assertTrue(off + " " + robot.lift.problem(), robot.lift.problem().contains("lift's place may be off by up to"));
        }
        System.out.printf(Locale.US, "After a power cut an untuned lift is off by up to %.1f%% of its range. %d of %d are not sure%n",
                100 * most / TOP, unsure, days);
        assertTrue(most < 0.08 * TOP && unsure < days / 2);
    }

    /** Nobody has written down how much power just holds it. So it has to find that out while it lifts. */
    @Test
    public void liftsWhatNobodyHasWeighed() {
        for (double pull : new double[] {0, 0.2, 0.38}) {
            build();
            lift.pull = pull;
            hardware.saveCalibration(RobotCalibration.untuned());
            connectUnweighed();
            for (double goal : new double[] {20, 5, 14}) {
                double took = finish(robot.lift.to(goal));
                assertTrue(pull + ": " + took, took < 1.3);
                for (int i = 0; i < 60; i++) {
                    loopOnce();
                    assertEquals("with " + pull, goal, height(), 0.6);
                }
            }
        }
    }

    /** They stay where they are, or go on as they were, and their encoders count all the time. */
    @Test
    public void goOnAfterTheCableOfTheirHubWasOff() {
        build();
        plugIntoOneHub();
        for (double seconds : new double[] {0.1, 0.4, 1.5}) {
            robot.run(robot.lift.to(20));
            robot.run(robot.arm.to(60));
            robot.run(robot.turret.to(90));
            loops(15);
            hardware.expansionHub.loseCable(seconds);
            loops(250);
            assertEquals(20, height(), 0.3);
            assertEquals(60, angle(), 1);
            assertEquals(90, turret.truePosition() / DEGREE, 1);
            for (PositionMotor each : new PositionMotor[] {robot.lift, robot.arm, robot.turret}) assertNull(each.problem());
            finish(robot.lift.to(3));
            finish(robot.arm.to(0));
            finish(robot.turret.to(-60));
        }
    }

    private void plugIntoOneHub() {
        hardware.expansionHub.plugIn("lift", "arm", "turret");
        connectTuned();
        robot.started(false);
    }

    /** Then it would run away. So it turns the encoder around, and says what to change. */
    @Test
    public void turnsAnEncoderAroundThatCountsTheWrongWay() {
        for (boolean tuned : new boolean[] {true, false}) {
            build();
            lift.countsBackward = true;
            if (!tuned) {
                hardware.saveCalibration(RobotCalibration.untuned());
                connectUntuned();
            }
            finish(robot.lift.to(18));
            loops(50);
            assertEquals(18, height(), 0.5);
            assertEquals(18, robot.lift.position(), 0.5);
            String problem = robot.lift.problem();
            assertTrue(problem, problem.contains(tuned ? "Tune Mechanisms" : "Write ticksPerUnit(-50.0) in Robot.java."));
            finish(robot.lift.to(3));
            loops(50);
            assertEquals(3, height(), 0.5);
            // The next program knows it from the start.
            robot.close();
            lift.moveTo(0);
            robot = new Robot();
            if (tuned) robot.connect(hardware);
            else connectUntuned();
            assertEquals(problem, robot.lift.problem());
            robot.run(robot.lift.to(10));
            loops(8);
            assertTrue(robot.lift.position() + " in", robot.lift.position() >= 0);
            loops(200);
            assertEquals(10, height(), 0.5);
            // And the one after that has the right number.
            robot.close();
            lift.moveTo(0);
            robot = new Robot();
            robot.lift.ticksPerUnit(-INCH).limits(0, TOP).gravity(0.14);
            hardware.saveCalibration(RobotCalibration.untuned());
            robot.connect(hardware);
            assertNull(robot.lift.problem());
            finish(robot.lift.to(10));
            loops(50);
            assertEquals(10, height(), 0.5);
            assertNull(robot.lift.problem());
        }
    }

    /** An arm falls, and a turret has nothing that pulls it to one side. */
    @Test
    public void turnsTheEncodersOfArmsAndTurretsAround() {
        arm.countsBackward = turret.countsBackward = true;
        robot.run(robot.arm.to(70));
        robot.run(robot.turret.to(-60));
        loops(300);
        assertEquals(70, angle(), 2);
        assertEquals(-60, turret.truePosition() / DEGREE, 2);
        assertTrue(robot.arm.problem().startsWith("arm's encoder counts down when its motor pushes up"));
        assertTrue(robot.turret.problem().startsWith("turret's encoder counts down"));
    }

    /** Nobody told it about the load. */
    @Test
    public void carriesALoad() {
        double usual = finish(robot.lift.to(20));
        finish(robot.lift.to(1));
        lift.pull *= 2.5;
        double loaded = finish(robot.lift.to(20));
        assertEquals("seconds", usual, loaded, 0.15);
        double lowest = 99;
        for (int i = 0; i < 100; i++) {
            loopOnce();
            lowest = Math.min(lowest, height());
        }
        assertEquals("it sinks", 20, lowest, 0.55);
        assertEquals(20, height(), 0.15);
    }

    /** Another robot leans on the arm. */
    @Test
    public void pushesBack() {
        finish(robot.arm.to(60));
        loops(50);
        double usual = arm.pull;
        for (double push : new double[] {0.25, -0.2}) {
            arm.pull = usual + push;
            double worst = 0;
            for (int i = 0; i < 100; i++) {
                loopOnce();
                worst = Math.max(worst, Math.abs(angle() - 60));
            }
            assertTrue("pushed away by " + worst, worst < 6);
            assertEquals(60, angle(), 1);
            arm.pull = usual;
            loops(100);
            assertEquals("and let go", 60, angle(), 1);
        }
    }

    /** No motor is that quick. The program was paused for a moment, for example, while somebody moved the lift. */
    @Test
    public void believesAnEncoderThatJumps() {
        finish(robot.lift.to(4));
        lift.moveTo(20 * INCH);
        double lowest = 99;
        for (int i = 0; i < 200; i++) {
            loopOnce();
            lowest = Math.min(lowest, height());
        }
        assertEquals("on its way back", 4, lowest, 0.5);
        assertEquals(4, height(), 0.2);
    }

    /** Nobody has tuned it, but its numbers are written in Robot.java. */
    @Test
    public void keepsToTheSpeedThatIsWrittenInTheCode() {
        hardware = new SimHardware(new SimConfig(), 1);
        robot = new Robot();
        robot.lift.ticksPerUnit(INCH).limits(0, TOP).speed(25, 200).gravity(0.12);
        hardware.motor("lift");
        lift = hardware.simMotor("lift");
        lift.lowestTicks = 0;
        lift.pull = 0.12;
        robot.connect(hardware);
        Command up = robot.lift.to(20);
        double fastest = 0, began = hardware.sim.seconds();
        robot.run(up);
        while (robot.scheduler().isRunning(up) && hardware.sim.seconds() - began < 5) {
            loopOnce();
            fastest = Math.max(fastest, lift.trueSpeed() / INCH);
        }
        assertEquals("seconds", 20 / 25.0 + 25 / 200.0, hardware.sim.seconds() - began, 0.3);
        assertEquals("inches per second", 25, fastest, 6);
        assertEquals(20, height(), 0.5);
    }

    /** Whether somebody has tuned it or not, on the way to a goal and with the stick. */
    @Test
    public void goesSlowerIfTheCodeWantsThat() {
        double free = lift.freeSpeed / INCH;
        for (boolean isTuned : new boolean[] {true, false}) {
            for (double share : new double[] {0.2, 0.4, 0.6}) {
                String about = "speed(" + share + "), tuned " + isTuned;
                build();
                if (!isTuned) hardware.saveCalibration(RobotCalibration.untuned());
                robot = new Robot();
                robot.lift.speed(share);
                if (!isTuned) robot.lift.ticksPerUnit(INCH).limits(0, TOP).gravity(0.12);
                robot.connect(hardware);
                robot.run(robot.lift.to(24));
                while (height() < 12) loopOnce();
                assertEquals(about, (isTuned ? 0.7 : 0.6) * share * free, lift.trueSpeed() / INCH, 0.03 * free);
                loops(500);
                robot.run(robot.lift.manual(() -> -1));
                while (height() > 12) loopOnce();
                assertEquals(about + ", with the stick", -share * free, lift.trueSpeed() / INCH, 0.07 * free);
            }
        }
        for (double nonsense : new double[] {0, 30, Double.NaN}) {
            assertThrows(IllegalArgumentException.class, () -> PositionMotor.lift("lift").speed(nonsense));
        }
    }

    @Test
    public void readsTuningFilesOfVersion12() {
        build("tilt", "loss");
        finish(robot.lift.to(15));
        finish(robot.arm.to(70));
        loops(60);
        assertEquals(15, height(), 0.2);
        assertEquals(70, angle(), 1);
    }

    /** The tuner of that version often found no delay at all, and thought that it could correct very firmly. */
    @Test
    public void doesNotShakeWithATuningFileOfVersion12() {
        turret.delay = 0.03;
        Map<String, Double> old = numbers(turret, DEGREE, "tilt", "loss");
        old.put("delay", 0.0);
        old.put("rate", 17.5);
        hardware.saveCalibration(RobotCalibration.untuned().withMechanism("turret", old));
        robot.close();
        robot = new Robot();
        robot.connect(hardware);
        for (double goal : new double[] {90, -40, 20}) {
            finish(robot.turret.to(goal));
            for (int i = 0; i < 60; i++) {
                loopOnce();
                assertEquals(goal, turret.truePosition() / DEGREE, 2);
            }
        }
    }

    /** Somebody has written far too much into Robot.java. */
    @Test
    public void isNeverTooStiff() {
        for (double perInch : new double[] {0.5, 5, 100}) {
            build();
            hardware.saveCalibration(RobotCalibration.untuned());
            robot = new Robot();
            robot.lift.ticksPerUnit(INCH).limits(0, TOP).gravity(0.12).stiffness(perInch);
            robot.connect(hardware);
            for (double goal : new double[] {25, 5, 14}) {
                finish(robot.lift.to(goal));
                for (int i = 0; i < 100; i++) {
                    assertEquals(perInch + " per inch", goal, height(), 0.6);
                    loopOnce();
                }
            }
        }
    }

    /** Then it stops at its goals, although nobody has tuned it. */
    @Test
    public void findsOutHowHeavyItIsWhileItMoves() {
        for (double heavy : new double[] {0.05, 0.12, 0.3}) {
            build();
            lift.timeConstant = heavy;
            hardware.saveCalibration(RobotCalibration.untuned());
            connectUntuned();
            String which = heavy + " s to get going";
            for (double goal : new double[] {12, 3, 20}) finish(robot.lift.to(goal));
            assertEquals(which, heavy, believes(), 0.3 * heavy);
            // Somebody holds it for a moment. That doesn't make it heavier.
            robot.run(robot.lift.to(4));
            loops(35);
            double low = lift.lowestTicks, high = lift.highestTicks;
            lift.lowestTicks = lift.highestTicks = lift.truePosition();
            loops(60);
            lift.lowestTicks = low;
            lift.highestTicks = high;
            loops(200);
            double learned = believes();
            assertEquals(which + ", after somebody held it", heavy, learned, 0.4 * heavy);
            finish(robot.lift.to(15));
            for (int i = 0; i < 100; i++) {
                assertEquals(which, 15, height(), 0.6);
                loopOnce();
            }
            robot.close();
            connectUntuned();
            assertEquals("in the next program", learned, believes(), 0.1 * heavy);
        }
    }

    private void connectUntuned() {
        robot = new Robot();
        robot.lift.ticksPerUnit(INCH).limits(0, TOP).gravity(0.14);
        robot.connect(hardware);
    }

    private void connectUnweighed() {
        robot = new Robot();
        robot.lift.ticksPerUnit(INCH).limits(0, TOP);
        robot.connect(hardware);
    }

    /** How many seconds the lift needs to get going, as far as it knows. */
    private double believes() {
        return robot.lift.measured().get("kA") / robot.lift.measured().get("kV");
    }

    /** Teams try their programs in the simulator before they have a robot. */
    @Test
    public void theSimulatorFitsAnEncoderThatCountsDown() {
        hardware = new SimHardware(new SimConfig(), 1);
        robot = new Robot();
        robot.lift.ticksPerUnit(-INCH).limits(0, TOP).gravity(0.12);
        robot.connect(hardware);
        hardware.matchMechanisms(robot);
        lift = hardware.simMotor("lift");
        finish(robot.lift.to(20));
        loops(50);
        assertEquals(20, height(), 0.3);
        assertNull(robot.lift.problem());
    }

    // ---- The next program ----------------------------------------------------------------------------------

    /** Ends the program that runs, and presses INIT on the next one some seconds later. */
    private void nextProgram(double seconds) {
        robot.close();
        hardware.advance(seconds);
        robot = new Robot();
        robot.connect(hardware);
    }

    /** Between two programs the lift sinks, and somebody turns the turret. The hub counts all of that. */
    @Test
    public void driverControlKnowsWhereTheyAre() {
        robot.run(robot.lift.to(18));
        robot.run(robot.arm.to(80));
        robot.run(robot.turret.to(-90));
        loops(45); // autonomous is cut off on the way
        double high = height();
        nextProgram(4);
        turret.moveTo(30 * DEGREE);
        assertTrue("the lift did not sink", high - height() > 1);
        robot.resume(180);
        loops(3);
        assertEquals(height(), robot.lift.position(), 0.05);
        assertEquals(angle(), robot.arm.position(), 0.3);
        assertEquals(30, robot.turret.position(), 0.3);
        assertTrue(robot.problems().toString(), robot.problems().isEmpty());
        robot.run(robot.lift.to(5));
        robot.run(robot.turret.to(0));
        loops(200);
        assertEquals(5, height(), 0.1);
        assertEquals(0, turret.truePosition() / DEGREE, 1.5);
    }

    /** People put everything where it starts, but sometimes they forget it. */
    @Test
    public void anAutonomousSaysWhenALiftIsStillUp() {
        robot.run(robot.lift.to(18));
        loops(200);
        nextProgram(1);
        loops(5);
        assertEquals(0, robot.lift.position(), 0.5);
        String problem = robot.lift.problem();
        assertTrue(problem, problem.startsWith("lift seems to be at 1") && problem.contains("begins with it at 0.0"));
        assertTrue(robot.problems().contains(problem));
        lift.moveTo(0);
        loops(5);
        nextProgram(1);
        assertNull(robot.lift.problem());
        robot.run(robot.lift.to(10));
        loops(200);
        assertEquals(10, height(), 0.1);
    }

    /** After that nobody knows where the lift is, so it has to be where it starts. */
    @Test
    public void aHubThatWasWithoutPowerCountsFromZero() {
        robot.run(robot.lift.to(18));
        loops(200);
        robot.close();
        build();
        robot.resume(180);
        assertEquals(0, robot.lift.position(), 0.01);
        assertNull(robot.lift.problem());
    }
}
