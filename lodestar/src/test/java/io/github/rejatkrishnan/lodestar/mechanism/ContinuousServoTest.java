package io.github.rejatkrishnan.lodestar.mechanism;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimEncoder;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.sim.SimMotor;
import java.util.Map;
import java.util.Random;
import org.junit.Before;
import org.junit.Test;

/** Arms, lifts and turrets on continuous servos. An encoder of their own says where they are. */
public class ContinuousServoTest {
    /** Ticks for one degree of the encoder that counts, and of the analog one. */
    private static final double DEGREE = 8192 / 360.0, ANALOG = 1024 / 360.0;

    private static final class Robot extends LodestarRobot {
        final PositionMotor it;

        Robot(PositionMotor mechanism) {
            it = add(mechanism);
            motors("a", "b", "c", "d");
            pinpoint("p", OdometryPod.GOBILDA_4_BAR);
            hideDashboard();
        }
    }

    private final SimHardware world = new SimHardware(new SimConfig(), 3);
    private final Random uneven = new Random(7);
    private final SimEncoder count = world.simEncoder("count");
    private double tick = DEGREE;
    private SimMotor servo; // the first one, and everything that it moves
    private Robot robot;

    @Before
    public void begin() {
        PositionMotor.forgetAll();
    }

    /** A turret with two servos that face each other. It turns 300 degrees per second. */
    private void turret() {
        connect(PositionMotor.turret("left", "right").servo().encoder("count"));
        load(300, 130);
        world.simMotor("right").joinShaft(servo, true);
    }

    /** An arm that points down a little when the program begins. Its weight takes a fifth of what the servo can do. */
    private void arm() {
        connect(PositionMotor.arm("arm").servo().encoder("count"));
        load(200, 0);
        servo.lowestTicks = -2 * tick;
        servo.highestTicks = 150 * tick;
        servo.turnsLikeAnArm(tick, -20);
        servo.pull = 0.2;
    }

    private void connect(PositionMotor mechanism) {
        robot = new Robot(mechanism);
        robot.connect(world);
        servo = world.simMotor(mechanism.motorNames()[0]);
    }

    private void load(double degreesPerSecond, double range) {
        servo.freeSpeed = degreesPerSecond * tick;
        servo.friction = 0.1;
        servo.lowestTicks = -range * tick;
        servo.highestTicks = range * tick;
        count.sitsOn(servo);
    }

    private void loop() {
        robot.loop();
        world.advance(0.007 + 0.001 * uneven.nextInt(7) + (uneven.nextInt(100) == 0 ? 0.02 : 0));
    }

    private void loops(int n) {
        for (int i = 0; i < n; i++) loop();
    }

    private double at() {
        return servo.truePosition() / tick;
    }

    /** Holds the mechanism at each place in turn, and presses A. */
    private class Person extends TuningConsole {
        final double[] places;
        int next, looked;
        String title = "";

        Person(double... degrees) {
            places = degrees;
        }

        @Override
        public Keys loop(String... lines) {
            ContinuousServoTest.this.loop();
            if (!lines[0].equals(title)) {
                title = lines[0];
                looked = 0;
                if (title.contains("show it")) next++;
            }
            boolean there = !title.contains("show it") || turnsTo(places[next - 1]);
            looked = there && looked < 80 ? looked + 1 : 0;
            Keys k = new Keys();
            k.yes = looked == 40;
            return k;
        }

        @Override
        public double seconds() {
            return world.clock().seconds();
        }
    }

    /** Somebody who can't bring it to the usual places, so they say its angle at two others. And who presses B by mistake whenever nobody asks for it. */
    private final class Careless extends Person {
        final double[] angles;
        int said;

        Careless(double[] angles, double... degrees) {
            super(degrees);
            this.angles = angles;
        }

        @Override
        public Keys loop(String... lines) {
            boolean asked = lines[0].startsWith("How many degrees"), can = String.join(" ", lines).contains("B: it can't get there");
            Keys k = super.loop(lines);
            if (asked) {
                double left = angles[said] - Double.parseDouble(lines[2].trim());
                k.yes = left == 0;
                k.up = left > 0;
                k.down = left < 0;
                if (k.yes) said++;
            } else if (can) {
                k.no = k.yes;
                k.yes = false;
            } else {
                k.no = !k.yes;
            }
            return k;
        }
    }

    /** One loop in which a hand turns it there. True when it has arrived. */
    private boolean turnsTo(double degrees) {
        double left = degrees - at();
        servo.moveTo((at() + Math.max(-1, Math.min(1, left))) * tick);
        return Math.abs(left) <= 1;
    }

    /** Saves these numbers. Then somebody turns it there, and the next program begins. */
    private void useIn(PositionMotor mechanism, Map<String, Double> numbers, double begins) {
        robot.close();
        servo.moveTo(begins * tick);
        world.advance(0.05);
        world.saveCalibration(RobotCalibration.untuned().withMechanism(mechanism.name(), numbers));
        robot = new Robot(mechanism);
        robot.connect(world);
    }

    /** Sends it there, and checks that it is there soon, hardly goes past it, and stays. */
    private void goes(double goal, double seconds, double mayPass) {
        double way = Math.signum(goal - at()), past = 0, until = world.clock().seconds() + seconds;
        robot.it.aim(goal);
        while (world.clock().seconds() < until) {
            loop();
            past = Math.max(past, way * (at() - goal));
        }
        assertTrue("it isn't at " + goal + " yet, but at " + at(), Math.abs(at() - goal) < 2);
        loops(60);
        assertEquals(goal, at(), 1.2);
        assertTrue(robot.it.atGoal());
        assertTrue("it went past " + goal + " by " + past, past < mayPass);
        assertNull(robot.it.problem());
    }

    @Test
    public void aTurretTunesItself() {
        turret();
        servo.mountedBackward = true;
        world.simMotor("right").joinShaft(servo, false);
        count.countsBackward = true;
        servo.fullAt = world.simMotor("right").fullAt = 0.5;
        Map<String, Double> t = robot.it.doTune(new Person(0, 90, -120, 120, 0));
        assertEquals("from half of its power on it turns no faster", 0.5, t.get("full"), 0.03);
        assertEquals(12.0 / 300, t.get("kV"), 0.002);
        assertFalse("servos like these coast", t.containsKey("brakes"));
        useIn(PositionMotor.turret("left", "right").servo().encoder("count"), t, 0);
        goes(90, 0.7, 4);
        goes(-100, 1.2, 4);
        goes(0, 0.8, 4);
        goes(5, 0.4, 4);
    }

    /** Some servos brake their load down to the speed that they are told, and others let it roll like a motor on a hub. */
    @Test
    public void findsOutWhetherAServoBrakesItself() {
        for (boolean coasts : new boolean[] {true, false}) {
            for (double degreesPerSecond : new double[] {150, 300, 450}) {
                PositionMotor.forgetAll();
                turret();
                servo.moveTo(0);
                servo.freeSpeed = degreesPerSecond * DEGREE;
                servo.coasts = world.simMotor("right").coasts = coasts;
                Map<String, Double> t = robot.it.doTune(new Person(0, 90, -120, 120, 0));
                assertEquals("a turret with " + degreesPerSecond + " degrees per second", !coasts, t.containsKey("brakes"));
            }
            PositionMotor.forgetAll();
            arm();
            servo.moveTo(0);
            servo.coasts = coasts;
            Map<String, Double> t = robot.it.doTune(new Person(20, 110, 5, 140, 0));
            assertEquals(!coasts, t.containsKey("brakes"));
            assertEquals("its weight", 12 * 0.2, t.get("kG"), 0.25);
            assertEquals("where it was when the person said so", -20, t.get("start"), 0.5);
            useIn(PositionMotor.arm("arm").servo().encoder("count"), t, 0);
            assertEquals("it has all of its numbers again", t, robot.it.measured());
            for (double goal : new double[] {90, 0, 60}) {
                robot.it.aim(goal);
                loops(150);
                assertEquals(goal, at() - 20, 1.2);
                assertTrue(robot.it.atGoal());
            }
        }
    }

    /** Not every arm can point straight up, or be level. */
    @Test
    public void isTunedByOtherAngles() {
        arm();
        servo.moveTo(0);
        Map<String, Double> t = robot.it.doTune(new Careless(new double[] {30, 75}, 50, 95, 5, 110, 0));
        assertEquals(DEGREE, t.get("ticksPerUnit"), 0.02 * DEGREE);
        assertEquals(-15, t.get("low"), 0.5);
        assertEquals(90, t.get("high"), 0.5);
        assertEquals("where it was when the person said so", -20, t.get("start"), 0.5);
        PositionMotor.forgetAll();
        arm();
        servo.moveTo(0);
        TuningConsole.Problem problem =
                assertThrows(TuningConsole.Problem.class, () -> robot.it.doTune(new Careless(new double[] {30, 38}, 50, 58)));
        assertEquals("Those two places are too close together. Try again with two that are further apart.", problem.getMessage());
    }

    @Test
    public void goesThereWithoutTuning() {
        connect(PositionMotor.turret("one").servo().encoder("count").ticksPerUnit(DEGREE).limits(-130, 130));
        load(240, 135);
        goes(100, 1.6, 9);
        goes(-100, 2.2, 9);
    }

    /** The first servo turns the other way, and so does its encoder. The second one faces it. */
    @Test
    public void servosMayFaceEitherWay() {
        connect(PositionMotor.turret("one", "two").servo().encoder("count").ticksPerUnit(DEGREE).limits(-130, 130).reversed().opposed(1));
        load(240, 135);
        servo.mountedBackward = count.countsBackward = true;
        world.simMotor("two").joinShaft(servo, false);
        goes(100, 1.6, 9);
        goes(-100, 2.2, 9);
    }

    /** An analog encoder always knows how it is turned, so somebody may turn the turret while the robot is switched off. */
    @Test
    public void anAnalogEncoderAlwaysKnowsItsAngle() {
        count.isAnalog = true;
        tick = ANALOG;
        turret();
        Map<String, Double> t = robot.it.doTune(new Person(0, 90, -120, 120, 0));
        assertEquals(ANALOG, t.get("ticksPerUnit"), 0.03);
        PositionMotor.forgetAll();
        useIn(PositionMotor.turret("left", "right").servo().encoder("count"), t, -75);
        assertEquals("it has all of its numbers again", t, robot.it.measured());
        loops(5);
        assertEquals(-75, robot.it.position(), 1.5);
        goes(40, 0.9, 4);
        goes(-110, 1.3, 4);
    }

    /**
     * This encoder turns six times as fast as the arm. So its voltage is the same again every 60 degrees, and the arm may be at any of these places. The
     * one counts that is closest to where a program begins.
     */
    @Test
    public void anAnalogEncoderMayTurnSeveralTimes() {
        count.isAnalog = true;
        tick = 6 * ANALOG;
        arm();
        Map<String, Double> t = robot.it.doTune(new Person(20, 110, 5, 140, 0));
        assertEquals(-20, t.get("start"), 0.5);
        for (double place : new double[] {-15, 10, 20}) {
            PositionMotor.forgetAll();
            useIn(PositionMotor.arm("arm").servo().encoder("count"), t, 20 + place);
            loops(5);
            assertEquals("40 degrees further down would be closer to that, but it can't get there", place, robot.it.position(), 1);
        }
        robot.it.aim(100);
        loops(150);
        assertEquals(100, at() - 20, 1.2);
        useIn(PositionMotor.arm("arm").servo().encoder("count"), t, 120);
        robot.it.doResume(100);
        loops(5);
        assertEquals("the last program has left it there", 100, robot.it.position(), 1);

        PositionMotor.forgetAll();
        useIn(PositionMotor.arm("arm").servo().encoder("count").limits(90, 120), t, 20 + 115);
        loops(5);
        assertEquals("the team has written that it stays up there", 115, robot.it.position(), 1);
    }

    /** Somebody has put it back on its shaft in another way. Then all of its places are wrong, and here it even seems to be where it can't get. */
    @Test
    public void saysThatItsEncoderIsOnInAnotherWay() {
        count.isAnalog = true;
        tick = ANALOG;
        turret();
        Map<String, Double> t = robot.it.doTune(new Person(0, 90, -120, 120, 0));
        useIn(PositionMotor.turret("left", "right").servo().encoder("count"), t, 110);
        assertNull(robot.it.problem());
        count.begins += 40 * ANALOG;
        useIn(PositionMotor.turret("left", "right").servo().encoder("count"), t, 110);
        String problem = robot.it.problem();
        assertTrue(problem, problem.startsWith("left seems to be at 1") && problem.contains(", but it can only go from -1"));
        assertTrue(problem, problem.endsWith("Has somebody taken its encoder off? Then run \"Lodestar 5: Tune Mechanisms\" again."));
    }

    private static final String DOES_NOT_COUNT = "one's encoder does not count. Check its cable, and the one of its servo. Until it does, only the stick"
            + " moves it.";

    /** A cable that comes off on the way looks like something in the way. So it is pushed back for a moment, and its encoder doesn't show that. */
    @Test
    public void noticesThatItsEncoderIsOff() {
        turret();
        Map<String, Double> t = robot.it.doTune(new Person(0, 90, -120, 120, 0));
        useIn(PositionMotor.turret("left", "right").servo().encoder("count"), t, 0);
        goes(20, 1, 4);
        count.unplugged = true;
        robot.it.aim(60);
        loops(60);
        assertEquals(DOES_NOT_COUNT.replace("one's", "left's"), robot.it.problem());
        assertEquals("it has stopped soon", 60, at(), 35);
        double before = at();
        for (int i = 0; i < 400; i++) {
            loop();
            assertEquals("a push now and then, one way and then the other", before, at(), 15);
        }
        before = at();
        Command hand = robot.it.manual(() -> 0.5);
        robot.run(hand);
        loops(20);
        assertTrue(at() > before + 5);
        robot.run(robot.it.manual(() -> 0));
        loops(20);
        before = at();
        loops(300);
        assertEquals("the driver has it now, so nothing else moves it", before, at(), 0.1);
    }

    /** Without its encoder, a driver moves it with the stick. It stays there, also when its encoder counts again, and doesn't go back to its last goal. */
    @Test
    public void staysWhereTheDriverHasLeftIt() {
        for (boolean analog : new boolean[] {false, true}) {
            count.isAnalog = analog;
            tick = analog ? ANALOG : DEGREE;
            PositionMotor.forgetAll();
            turret();
            servo.moveTo(0);
            Map<String, Double> t = robot.it.doTune(new Person(0, 90, -120, 120, 0));
            useIn(PositionMotor.turret("left", "right").servo().encoder("count"), t, 0);
            goes(-20, 1, 6);
            count.unplugged = true;
            robot.it.aim(40);
            loops(100);
            Command hand = robot.it.manual(() -> 0.4);
            robot.run(hand);
            loops(40);
            robot.scheduler().cancel(hand);
            loops(20);
            double left = at();
            for (int i = 0; i < 300; i++) {
                loop();
                assertEquals("nothing pushes it any more", 0, world.simServo("left").signal(), 0.05);
            }
            count.unplugged = false;
            for (int i = 0; i < 300; i++) {
                loop();
                if (i == 50) servo.moveTo(servo.truePosition() + 6 * tick); // somebody touches it, so its encoder counts
                assertEquals("i " + i, left, at(), 9);
            }
            assertEquals(left, at(), 9);
            assertTrue(robot.it.problem(), robot.it.problem().contains("did not count for a moment"));
            servo.moveTo(servo.truePosition() + 20 * tick);
            loops(100);
            assertEquals("now it holds its place again", left, at(), 9);
            robot.close();
        }
    }

    /** Its next goal counts again: short pushes show whether its encoder is back, and then it goes there. */
    @Test
    public void goesToTheNextGoalAfterTheDriverHasLeftIt() {
        for (boolean analog : new boolean[] {false, true}) {
            count.isAnalog = analog;
            tick = analog ? ANALOG : DEGREE;
            PositionMotor.forgetAll();
            turret();
            servo.moveTo(0);
            Map<String, Double> t = robot.it.doTune(new Person(0, 90, -120, 120, 0));
            useIn(PositionMotor.turret("left", "right").servo().encoder("count"), t, 0);
            goes(-20, 1, 6);
            count.unplugged = true;
            robot.it.aim(40);
            loops(100);
            Command hand = robot.it.manual(() -> 0.4);
            robot.run(hand);
            loops(20);
            robot.scheduler().cancel(hand);
            loops(300);
            robot.it.aim(-60);
            count.unplugged = false;
            loops(400);
            assertEquals(-60, robot.it.position(), 1);
            if (analog) assertEquals(-60, at(), 1.5);
            else assertTrue(robot.it.problem(), robot.it.problem().contains("may be off by up to")); // nobody knows how far it went without its encoder
            robot.close();
        }
    }

    /** Then the encoder begins to count in the middle of the way, right away as fast as the turret moves. Nothing can start as quickly. */
    @Test
    public void seesThatItHasNotCountedForAMoment() {
        turret();
        Map<String, Double> t = robot.it.doTune(new Person(0, 90, -120, 120, 0));
        useIn(PositionMotor.turret("left", "right").servo().encoder("count"), t, 0);
        goes(-100, 1, 4);
        robot.it.aim(100);
        loops(20);
        count.unplugged = true;
        loops(15);
        count.unplugged = false;
        loops(150);
        assertEquals(100, at(), 8);
        assertEquals("left's encoder did not count for a moment. Check its cable.", robot.it.problem());

        useIn(PositionMotor.turret("left", "right").servo().encoder("count"), t, 0);
        goes(-100, 1, 4);
        robot.it.aim(100);
        loops(20);
        count.unplugged = true;
        loops(32);
        count.unplugged = false;
        loops(150);
        assertEquals("it has missed more", 100, at(), 15);
        assertTrue(robot.it.problem(), robot.it.problem().startsWith("left's place may be off by up to "));
        assertEquals("the place that it believes is as far off as it says", at(), robot.it.position(),
                Double.parseDouble(robot.it.problem().replaceAll(".*up to ([0-9.]+), .*", "$1")));
    }

    /** Its place may be off by a lot now. So what stops it near one of its ends may be something else. */
    @Test
    public void doesNotTakeEverythingForItsEnd() {
        turret();
        servo.timeConstant = 0.15;
        Map<String, Double> t = robot.it.doTune(new Person(0, 90, -120, 120, 0));
        useIn(PositionMotor.turret("left", "right").servo().encoder("count"), t, 0);
        goes(-100, 1.5, 4);
        robot.it.aim(-40);
        loops(20);
        count.unplugged = true;
        loops(80);
        count.unplugged = false;
        loops(400);
        double most = Double.parseDouble(robot.it.problem().replaceAll(".*up to ([0-9.]+), .*", "$1")), off = robot.it.position() - at();
        assertTrue("it may be off by " + most, most > 50);
        servo.lowestTicks = servo.truePosition() - 30 * tick;
        robot.it.aim(-128);
        loops(300);
        assertTrue(robot.it.isBlocked());
        assertEquals("it still believes the same", off, robot.it.position() - at(), 3);
    }

    /** A turret that something has held sets off from rest, however long it was held. So its encoder was right. */
    @Test
    public void whatHasHeldItIsNoLooseCable() {
        turret();
        Map<String, Double> t = robot.it.doTune(new Person(0, 90, -120, 120, 0));
        for (int held = 5; held < 60; held += 6) {
            useIn(PositionMotor.turret("left", "right").servo().encoder("count"), t, 0);
            goes(-80, 1, 4);
            robot.it.aim(100);
            loops(10);
            servo.highestTicks = servo.truePosition();
            servo.gives = 3 * tick;
            loops(held);
            servo.highestTicks = 130 * tick;
            loops(200);
            assertEquals("held for " + held + " loops", 100, at(), 1.2);
            assertNull(robot.it.problem());
        }
    }

    /** Then the turret doesn't move, and nobody can say where it is once the encoder counts again. But it goes on, slowly where its ends may be. */
    @Test
    public void goesOnWhenItsServosHavePowerAgain() {
        turret();
        SimMotor other = world.simMotor("right");
        Map<String, Double> t = robot.it.doTune(new Person(0, 90, -120, 120, 0));
        useIn(PositionMotor.turret("left", "right").servo().encoder("count"), t, 0);
        goes(-20, 1, 4);
        servo.powerOff = other.powerOff = true;
        robot.it.aim(50);
        loops(200);
        assertEquals(-20, at(), 1.2);
        assertEquals(DOES_NOT_COUNT.replace("one's", "left's"), robot.it.problem());
        servo.powerOff = other.powerOff = false;
        loops(400);
        assertEquals(50, at(), 1.2);
        assertTrue(robot.it.problem(), robot.it.problem().startsWith("left's place may be off by up to "));
        assertTrue(robot.it.problem(), robot.it.problem().contains(", because its encoder did not count for a moment."));
    }

    /** This encoder says the same again every 60 degrees. But without power, the turret can't have moved, so it must still be at the first of them. */
    @Test
    public void isWhereItWasAfterItsServosHadNoPower() {
        count.isAnalog = true;
        tick = 6 * ANALOG;
        turret();
        SimMotor other = world.simMotor("right");
        Map<String, Double> t = robot.it.doTune(new Person(0, 90, -120, 120, 0));
        useIn(PositionMotor.turret("left", "right").servo().encoder("count"), t, 0);
        for (int off = 120; off < 240; off += 13) {
            goes(-20, 1.5, 4);
            servo.powerOff = other.powerOff = true;
            robot.it.aim(100);
            loops(off);
            assertEquals(DOES_NOT_COUNT.replace("one's", "left's"), robot.it.problem());
            servo.powerOff = other.powerOff = false;
            loops(400);
            assertEquals("after " + off + " loops without power", 100, at(), 1.2);
            assertEquals("left's encoder did not count for a moment. Check its cable.", robot.it.problem());
            useIn(PositionMotor.turret("left", "right").servo().encoder("count"), t, 0);
        }
    }

    /** Its servo has no power when the program begins. */
    @Test
    public void doesNotMoveAtAllWhenTheProgramBegins() {
        connect(PositionMotor.turret("one").servo().encoder("count").ticksPerUnit(DEGREE).limits(-130, 130));
        load(240, 135);
        servo.powerOff = true;
        robot.it.aim(40);
        loops(200);
        assertEquals(DOES_NOT_COUNT, robot.it.problem());
        servo.powerOff = false;
        loops(400);
        assertEquals(40, at(), 1.2);
    }

    /** Then it only leans on what holds it, and springs back a little. As soon as the way is free, it goes on. */
    @Test
    public void goesOnOnceTheWayIsFree() {
        turret();
        isHeldForAWhile();
    }

    /** This one trembles a little even when it stands still, and that is no movement. */
    @Test
    public void goesOnOnceTheWayIsFreeWithAnAnalogEncoder() {
        count.isAnalog = true;
        tick = ANALOG;
        turret();
        isHeldForAWhile();
    }

    private void isHeldForAWhile() {
        Map<String, Double> t = robot.it.doTune(new Person(0, 90, -120, 120, 0));
        for (double gives : new double[] {0, 4, 13}) {
            servo.highestTicks = 130 * tick;
            useIn(PositionMotor.turret("left", "right").servo().encoder("count"), t, 0);
            servo.highestTicks = 30 * tick;
            servo.gives = gives * tick;
            robot.it.aim(100);
            loops(150);
            for (int i = 0; i < 150; i++) {
                assertTrue(robot.it.isBlocked());
                double given = world.simServo("left").signal() / servo.fullAt;
                assertTrue("it still gets " + given, given > -0.1 && given < 0.45);
                loop();
            }
            assertNull(robot.it.problem());
            servo.highestTicks = 130 * tick;
            loops(180);
            assertEquals(100, at(), 1.6);
            assertTrue(robot.it.atGoal());
        }
    }

    /** Nobody has measured its weight. So once it has shown that its encoder counts, it gets another try, or it would hang far below what holds it. */
    @Test
    public void anUntunedArmComesBackToWhatHoldsIt() {
        connect(PositionMotor.arm("arm").servo().encoder("count").ticksPerUnit(DEGREE).limits(-20, 130).startsAt(-20));
        load(200, 0);
        servo.lowestTicks = -2 * tick;
        servo.highestTicks = 60 * tick;
        servo.turnsLikeAnArm(tick, -20);
        servo.pull = 0.25;
        robot.it.aim(100);
        loops(600);
        assertTrue(robot.it.isBlocked());
        assertNull(robot.it.problem());
        assertEquals(60, at(), 3);
    }

    /** A push that only fits a light arm would not lift this one. Then it would look as if its encoder were off. */
    @Test
    public void aHeavyArmMayBeHeldFromBelow() {
        arm();
        servo.pull = 0.42;
        Map<String, Double> t = robot.it.doTune(new Person(20, 110, 5, 140, 0));
        useIn(PositionMotor.arm("arm").servo().encoder("count"), t, 0);
        robot.it.aim(60);
        loops(200);
        assertEquals(60, at() - 20, 1.2);
        servo.lowestTicks = 40 * tick;
        robot.it.aim(-10);
        for (int i = 0; i < 400; i++) {
            loop();
            assertNull(robot.it.problem());
        }
        assertTrue(robot.it.isBlocked());
        servo.lowestTicks = -2 * tick;
        loops(200);
        assertEquals(-10, at() - 20, 1.2);
    }

    /** The voltage jumps to where nothing can have turned it so quickly. So this shows at once, also when the cable makes contact again. */
    @Test
    public void goesOnWhenALooseAnalogCableMakesContactAgain() {
        for (double open : new double[] {0, 1.1, 3.3}) {
            PositionMotor.forgetAll();
            SimEncoder volts = world.simEncoder("volts" + open);
            volts.isAnalog = true;
            volts.open = open;
            tick = ANALOG;
            connect(PositionMotor.turret("one").servo().encoder("volts" + open).ticksPerUnit(ANALOG).limits(-130, 130));
            load(240, 135);
            servo.moveTo(0);
            volts.sitsOn(servo);
            world.advance(0.05);
            goes(20, 1, 9);
            volts.unplugged = true;
            robot.it.aim(-60);
            double before = at();
            loops(150);
            assertEquals("one's encoder does not count. Check its cable, and the one of its servo. Until it does, only the stick moves it.",
                    robot.it.problem());
            assertEquals("it has stopped soon", before, at(), 45);
            volts.unplugged = false;
            loops(150);
            assertEquals(-60, at(), 2);
            assertEquals("one's encoder did not count for a moment. Check its cable.", robot.it.problem());
            robot.close();
        }
    }

    /** A turret with gears between it and its encoder. So that says the same again after each turn of its own. */
    private Map<String, Double> gearedTurret(double turns, double degreesPerSecond, double timeConstant) {
        PositionMotor.forgetAll();
        count.isAnalog = true;
        tick = turns * ANALOG;
        turret();
        load(degreesPerSecond, 130);
        servo.timeConstant = timeConstant;
        servo.moveTo(0);
        Map<String, Double> t = robot.it.doTune(new Person(0, 90, -120, 120, 0));
        useIn(PositionMotor.turret("left", "right").servo().encoder("count"), t, 0);
        return t;
    }

    /** What its analog encoder says right now, in volts. */
    private double sees() {
        double turns = (at() * tick + count.begins) / 1024;
        return 3.3 * (turns - Math.floor(turns));
    }

    /**
     * Heavy ones roll on for a while before they stop, by about half a turn of this encoder. Sometimes it says about the same by then as its port without
     * the cable. Then nothing jumps when that is back.
     */
    @Test
    public void knowsHowFarItHasRolledOnWithoutItsCable() {
        int doubts = 0;
        for (double heavy : new double[] {0.2, 0.3}) {
            Map<String, Double> t = gearedTurret(6, 200, heavy);
            for (int before = 30; before < 90; before += 5) {
                useIn(PositionMotor.turret("left", "right").servo().encoder("count"), t, 0);
                robot.it.aim(-100);
                loops(250);
                robot.it.aim(100);
                loops(before);
                count.open = (sees() + 1.65) % 3.3;
                count.unplugged = true;
                loops(150);
                count.unplugged = false;
                loops(700);
                assertEquals("after " + before + " loops", 100, at(), 1.6);
                assertTrue(robot.it.atGoal());
                if (robot.it.problem().contains("may be off")) doubts++;
            }
            robot.close();
        }
        assertEquals("so often it isn't sure, out of 24", 1, doubts, 3);
    }

    /** Without its cable, the port says by chance what the encoder has said just before. So nothing jumps before the cable is back. */
    @Test
    public void knowsThatItsCableHasBeenOffForAWhile() {
        Map<String, Double> t = gearedTurret(3, 170, 0.15);
        for (int off = 6; off <= 96; off += 6) {
            useIn(PositionMotor.turret("left", "right").servo().encoder("count"), t, 0);
            goes(-100, 1.5, 6);
            robot.it.aim(100);
            loops(20);
            count.open = sees();
            count.unplugged = true;
            loops(off);
            count.unplugged = false;
            loops(700);
            assertEquals("after " + off + " loops without it", 100, at(), 1.6);
            assertTrue(robot.it.atGoal());
        }
    }

    /** Once the turret has stopped, its encoder has to say just what the port says without the cable. So nothing jumps when that is back. */
    @Test
    public void aShortPushShowsThatItsCableIsBack() {
        Map<String, Double> t = gearedTurret(1, 240, 0.1);
        useIn(PositionMotor.turret("left", "right").servo().encoder("count"), t, 0);
        goes(-100, 1.5, 6);
        robot.it.aim(100);
        loops(40);
        count.open = sees() + 0.18;
        count.unplugged = true;
        loops(60);
        double there = count.open / 3.3 * 1024 - count.begins;
        assertEquals("about there", there / tick, at(), 15);
        servo.moveTo(there);
        loops(3);
        count.unplugged = false;
        loops(10);
        assertEquals(DOES_NOT_COUNT.replace("one's", "left's"), robot.it.problem());
        loops(400);
        assertEquals(100, at(), 1.6);
        assertTrue(robot.it.atGoal());
    }

    /** Its cable was off, and nothing has jumped before it is back. Something stops the turret right then, so it can't see how that rolls to its stop. */
    @Test
    public void aShortPushShowsThatItsCableWasOffBefore() {
        Map<String, Double> t = gearedTurret(3, 170, 0.15);
        goes(-100, 1.5, 6);
        robot.it.aim(100);
        loops(30);
        count.open = sees();
        count.unplugged = true;
        loops(12);
        servo.highestTicks = servo.truePosition();
        count.unplugged = false;
        loops(30);
        assertEquals(DOES_NOT_COUNT.replace("one's", "left's"), robot.it.problem());
        servo.highestTicks = 130 * tick;
        loops(500);
        assertEquals(100, at(), 1.6);
        assertTrue(robot.it.atGoal());
    }

    /** The same, but something has held the turret until shortly before the cable is back. Then nobody can tell which turn it is, so it says that. */
    @Test
    public void saysThatNobodyKnowsWhichTurnItIs() {
        Map<String, Double> t = gearedTurret(3, 170, 0.15);
        robot.it.aim(-100);
        loops(150);
        servo.highestTicks = -85 * tick;
        robot.it.aim(100);
        loops(70);
        count.open = sees();
        count.unplugged = true;
        loops(30);
        servo.highestTicks = 130 * tick;
        loops(30);
        count.unplugged = false;
        loops(400);
        assertEquals("it is one turn of its encoder further back than it believes", robot.it.position() - 120, at(), 1);
        String problem = "left's place may be off by up to 120, because its encoder did not count for a moment. Put it where it belongs at INIT, and press"
                + " INIT again.";
        assertEquals(problem, robot.it.problem());
        count.open = (sees() + 1.65) % 3.3;
        count.unplugged = true;
        loops(50);
        count.unplugged = false;
        loops(400);
        assertEquals("a second time shows nothing new", problem, robot.it.problem());
    }

    /** Somebody has turned it by hand meanwhile, about half a turn of its encoder. */
    @Test
    public void saysThatItMayAsWellBeSomewhereElse() {
        Map<String, Double> t = gearedTurret(3, 170, 0.1);
        useIn(PositionMotor.turret("left", "right").servo().encoder("count"), t, 35);
        loops(5);
        assertEquals(35, robot.it.position(), 1);
        assertNull(robot.it.problem());
        PositionMotor.forgetAll();
        useIn(PositionMotor.turret("left", "right").servo().encoder("count"), t, 50);
        String problem = robot.it.problem();
        assertTrue(problem, problem.matches("left seems to be at (49|50)[.][0-9], but it may as well be at -(69|70)[.][0-9], because its encoder says the same"
                + " there. Put it closer to -?0[.][0-9], and press INIT again[.]"));
        useIn(PositionMotor.turret("left", "right").servo().encoder("count").limits(-40, 100), t, 50);
        assertNull("this one can't be at -70", robot.it.problem());
    }

    /** Friction holds it at first, and nobody has measured yet how much that is. So it is not blocked, only pushed a little harder bit by bit. */
    @Test
    public void goesAShortWayWithoutTuning() {
        for (int i = 0; i < 6; i++) {
            PositionMotor.forgetAll();
            SimEncoder volts = world.simEncoder("volts" + i);
            volts.isAnalog = true;
            tick = ANALOG;
            connect(PositionMotor.turret("one").servo().encoder("volts" + i).ticksPerUnit(ANALOG).limits(-130, 130));
            load(i < 3 ? 240 : 450, 135);
            servo.friction = 0.1 + 0.05 * (i % 3);
            servo.moveTo(0);
            volts.sitsOn(servo);
            world.advance(0.05);
            for (double goal : new double[] {10, 8, 11, 9, 7}) {
                robot.it.aim(goal);
                double furthest = 0, from = at();
                for (int j = 0; j < 200; j++) {
                    loop();
                    assertFalse("it is blocked at " + at() + " on its way to " + goal, robot.it.isBlocked());
                    furthest = Math.max(furthest, (from - at()) * Math.signum(goal - from));
                }
                assertEquals(goal, at(), 1.6);
                assertEquals("it was pushed back on its way to " + goal, 0, furthest, 0.5);
            }
            robot.close();
        }
    }

    /** Without its cable, this port happens to say about the same as before. So nothing jumps, but it doesn't turn along either. */
    @Test
    public void noticesAnAnalogEncoderThatIsStuck() {
        count.isAnalog = true;
        tick = ANALOG;
        turret();
        Map<String, Double> t = robot.it.doTune(new Person(0, 90, -120, 120, 0));
        useIn(PositionMotor.turret("left", "right").servo().encoder("count"), t, 0);
        goes(20, 1, 4);
        count.open = (count.begins + 20 * ANALOG) / 1024 * 3.3;
        count.unplugged = true;
        robot.it.aim(80);
        loops(100);
        assertEquals(DOES_NOT_COUNT.replace("one's", "left's"), robot.it.problem());
        assertEquals("it has stopped soon", 80, at(), 40);
    }

    /** Nobody can rely on a cable like this. So once it has come back ten times, the turret stays where it is, and only the stick moves it. */
    @Test
    public void givesUpOnACableThatFlickers() {
        count.isAnalog = true;
        tick = ANALOG;
        turret();
        Map<String, Double> t = robot.it.doTune(new Person(0, 90, -120, 120, 0));
        useIn(PositionMotor.turret("left", "right").servo().encoder("count"), t, 0);
        goes(-40, 1, 6);
        for (int i = 0; i < 12; i++) {
            robot.it.aim(i % 2 == 0 ? 0 : -40);
            loops(20);
            count.unplugged = true;
            loops(20);
            count.unplugged = false;
        }
        loops(20);
        double before = at();
        for (int i = 0; i < 400; i++) {
            loop();
            assertEquals("nothing pushes it any more", 0, world.simServo("left").signal(), 0.05);
        }
        assertEquals(before, at(), 0.5);
        assertEquals(DOES_NOT_COUNT.replace("one's", "left's"), robot.it.problem());
        robot.run(robot.it.manual(() -> 0.5));
        loops(20);
        assertTrue(at() > before + 5);
    }

    /** The same at a motor port, where nothing jumps. */
    @Test
    public void givesUpOnAnEncoderThatStopsAgainAndAgain() {
        turret();
        Map<String, Double> t = robot.it.doTune(new Person(0, 90, -120, 120, 0));
        useIn(PositionMotor.turret("left", "right").servo().encoder("count"), t, 0);
        int back = 0;
        for (int i = 0; i < 12; i++) {
            count.unplugged = true;
            robot.it.aim(i % 2 == 0 ? 20 : -20);
            loops(90);
            count.unplugged = false;
            loops(200);
            if (!robot.it.problem().contains("does not count")) back++;
        }
        assertEquals("it went on so often", 10, back);
        for (int i = 0; i < 400; i++) {
            loop();
            assertEquals("nothing pushes it any more", 0, world.simServo("left").signal(), 0.05);
        }
    }

    /** A servo that something holds gets hot, however often a program sends it on. So it gets all of its power only once in a while. */
    @Test
    public void isPushedNoHarderWhenItIsSentAgain() {
        turret();
        Map<String, Double> t = robot.it.doTune(new Person(0, 90, -120, 120, 0));
        for (boolean anew : new boolean[] {true, false}) {
            servo.highestTicks = 130 * tick;
            useIn(PositionMotor.turret("left", "right").servo().encoder("count"), t, 0);
            servo.highestTicks = 30 * tick;
            robot.it.aim(100);
            loops(100);
            double sum = 0, most = 0, last = 0;
            int back = 0;
            for (int i = 0; i < 600; i++) {
                if (anew && i % 12 == 0) robot.run(robot.it.to(100)); // each time a new command
                if (!anew) robot.it.aim(i / 12 % 2 == 0 ? 100 : 92);
                loop();
                double given = world.simServo("left").signal() / servo.fullAt;
                sum += Math.abs(given);
                most = Math.max(most, given);
                if (given < -0.2 && last >= -0.2) back++;
                last = given;
            }
            assertEquals("on average", 0.4, sum / 600, 0.15);
            assertTrue("but it does try again, with " + most, most > 0.9);
            assertTrue("one push back shows that its encoder counts, but there were " + back, back <= 3);
            assertEquals(30, at(), 3);
        }
    }

    /** Its servo still holds an arm about where it was. But only for a while, because nobody knows whether that is still right. */
    @Test
    public void anArmDoesNotFallAtOnceWithoutItsEncoder() {
        count.isAnalog = true;
        tick = ANALOG;
        arm();
        Map<String, Double> t = robot.it.doTune(new Person(20, 110, 5, 140, 0));
        useIn(PositionMotor.arm("arm").servo().encoder("count"), t, 0);
        robot.it.aim(0);
        loops(150);
        assertEquals(0, at() - 20, 1.2);
        robot.it.aim(20);
        loops(8);
        count.unplugged = true;
        loops(700);
        assertEquals(15, at() - 20, 20);
        loops(800);
        assertEquals("nothing holds it any more", 0, world.simServo("arm").signal(), 0);
        assertEquals("so it lies at its lowest place", -2, at(), 0.1);
        count.unplugged = false;
        loops(300);
        assertEquals("and goes on from there", 20, at() - 20, 1.2);
    }

    /** The encoder's hub has no power for a moment, and counts from zero after that. The turret still knows where it is. */
    @Test
    public void staysWhereItIsWhenItsHubBeginsAnew() {
        world.expansionHub.plugIn("count");
        connect(PositionMotor.turret("one").servo().encoder("count").ticksPerUnit(DEGREE).limits(-130, 130));
        load(240, 135);
        goes(70, 1.3, 9);
        world.expansionHub.losePower(0.4);
        loops(150);
        assertEquals(70, at(), 2);
        goes(-30, 1.3, 9);
    }

    /** Its encoder trembles by a tick or two, and here a tick is much of its way. That is no swinging, so it may still hold its place firmly. */
    @Test
    public void aShortTurretMayHaveAnAnalogEncoder() {
        count.isAnalog = true;
        tick = ANALOG;
        for (double range : new double[] {10, 15, 20}) {
            PositionMotor.forgetAll();
            turret();
            servo.moveTo(0);
            servo.lowestTicks = -(range + 2) * tick;
            servo.highestTicks = (range + 2) * tick;
            Map<String, Double> t = robot.it.doTune(new Careless(new double[] {0, range}, 0, range, -range, range, 0));
            assertTrue(t.toString(), t.get("rate") > 5);
        }
    }

    /** The cable of its encoder may come off while it tunes itself. Then nobody sees where its ends are, and a servo soon gets hot there. */
    @Test
    public void stopsPushingOnceItsEncoderIsSilentWhileItIsTuned() {
        for (boolean analog : new boolean[] {false, true}) {
            count.isAnalog = analog;
            tick = analog ? ANALOG : DEGREE;
            for (double off : new double[] {0.5, 1, 2, 3, 4, 6, 8}) {
                PositionMotor.forgetAll();
                arm();
                double[] pushed = {0};
                String said = assertThrows(TuningConsole.Problem.class, () -> robot.it.doTune(new Person(20, 110, 0, 140, 0) {
                    double began = Double.NaN;

                    @Override
                    public Keys loop(String... lines) {
                        double before = seconds();
                        if (Double.isNaN(began) && lines[2].startsWith("Measuring")) began = before;
                        count.unplugged = before - began > off;
                        Keys k = super.loop(lines);
                        if (before > began && Math.abs(servo.trueSpeed()) < 5 * tick && Math.abs(world.simServo("arm").signal()) > 0.4) {
                            pushed[0] += seconds() - before;
                        }
                        return k;
                    }
                })).getMessage();
                assertTrue("after " + off + " s: " + said, said.startsWith(analog ? "The encoder \"count\" suddenly said something else. Check its cable"
                        : "It stopped at ") && said.contains("cable"));
                assertTrue("after " + off + " s, it was pushed against its end for " + pushed[0] + " s", pushed[0] < 3.5);
                count.unplugged = false;
                robot.close();
                servo.moveTo(0);
            }
        }
    }

    /** With 70 percent of what the servo can lift at all, it still tunes itself. */
    @Test
    public void saysWhatIsTooHeavy() {
        for (double pull : new double[] {0.8, 0.95}) {
            PositionMotor.forgetAll();
            arm();
            servo.moveTo(0);
            servo.pull = pull;
            String said = assertThrows(TuningConsole.Problem.class, () -> robot.it.doTune(new Person(20, 110, 5, 140, 0))).getMessage();
            assertTrue(said, said.contains(pull < 0.9 ? "it is not too heavy for its servo." : "that nothing is stuck, and that it is not too heavy."));
        }
        servo.pull = 0.7;
        PositionMotor.forgetAll();
        assertEquals(0.7 * 12, robot.it.doTune(new Person(20, 110, 5, 140, 0)).get("kG"), 0.7);
    }

    /** Its cable is off, or the robot configuration has it at another port. */
    @Test
    public void namesTheEncoderThatDoesNotCount() {
        for (boolean analog : new boolean[] {false, true}) {
            count.isAnalog = analog;
            count.unplugged = true;
            turret();
            assertEquals("The encoder \"count\" did not count. Check its cable, and that the robot configuration has it at the right port.",
                    assertThrows(TuningConsole.Problem.class, () -> robot.it.doTune(new Person(0, 90, -120, 120, 0))).getMessage());
        }
    }

    /** A normal servo that is a continuous one in the robot configuration goes somewhere and stops there, however long it is told to turn. */
    @Test
    public void saysThatItIsANormalServo() {
        connect(PositionMotor.turret("one").servo().encoder("count"));
        load(300, 140);
        try {
            robot.it.doTune(new Person(0, 90, -120, 120, 0) {
                @Override
                public Keys loop(String... lines) {
                    Keys k = super.loop(lines);
                    double told = world.simServo("one").signal();
                    if (!title.contains("show it") && !Double.isNaN(told)) servo.moveTo((at() + 0.3 * (140 * told - at())) * tick);
                    return k;
                }
            });
            fail("this can't be right");
        } catch (TuningConsole.Problem e) {
            assertTrue(e.getMessage(), e.getMessage().contains("leave out .encoder(...)"));
        }
    }
}
