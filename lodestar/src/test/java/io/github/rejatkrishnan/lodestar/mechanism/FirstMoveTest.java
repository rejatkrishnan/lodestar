package io.github.rejatkrishnan.lodestar.mechanism;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.sim.SimMotor;
import java.util.Random;
import org.junit.Test;

/**
 * Lifts, arms and turrets that nobody has tuned. Their encoder is the one on the motor, or a REV Through Bore Encoder on the mechanism's own
 * shaft that counts up to fifteen times faster. The robot's configuration only knows the motor.
 */
public class FirstMoveTest {
    /** Ticks in a turn of the Through Bore Encoder, and in a turn of the shaft of a 312 RPM goBILDA motor. */
    private static final double THROUGH_BORE = 8192, MOTOR = 537.7;

    /** Inches of string in a turn of the lift's spool, and turns of the motor for one of the arm and one of the turret. */
    private static final double SPOOL = 4.4, ARM_GEAR = 4, TURRET_GEAR = 6;

    /** The limits in the code. The real ends of all but the lowest are a little further out. */
    private static final double[] LOWEST = {0, -40, -160}, HIGHEST = {26, 110, 160}, BEYOND = {1, 5, 10};

    /** How close counts as there, in inches and degrees. */
    private static final double[] TOLERANCE = {0.5, 2, 1.5};

    private static final class Robot extends LodestarRobot {
        final PositionMotor lift = add(PositionMotor.lift("lift", "helper"));
        final PositionMotor arm = add(PositionMotor.arm("arm"));
        final PositionMotor turret = add(PositionMotor.turret("turret"));
        final PositionMotor[] all = {lift, arm, turret};

        Robot(double[] ticks) {
            motors("a", "b", "c", "d");
            pinpoint("p", OdometryPod.GOBILDA_4_BAR);
            hideDashboard();
            for (int i = 0; i < 3; i++) all[i].ticksPerUnit(ticks[i]).limits(LOWEST[i], HIGHEST[i]).startsAt(i < 2 ? LOWEST[i] : 0);
        }
    }

    private Random random = new Random(7);
    private SimHardware hardware;
    private Robot robot;
    private final double[] ticks = new double[3];
    private final SimMotor[] motors = new SimMotor[3];
    private SimMotor helper;

    /** Makes up another robot. */
    private void build(boolean throughBore) {
        PositionMotor.forgetAll();
        hardware = new SimHardware(new SimConfig(), random.nextInt());
        hardware.saveCalibration(RobotCalibration.untuned());
        double[] own = {MOTOR / SPOOL, MOTOR * ARM_GEAR / 360, MOTOR * TURRET_GEAR / 360};
        double[] fine = {THROUGH_BORE / SPOOL, THROUGH_BORE / 360, THROUGH_BORE / 360};
        String[] names = {"lift", "arm", "turret"};
        for (int i = 0; i < 3; i++) {
            hardware.motor(names[i]);
            ticks[i] = throughBore ? fine[i] : own[i];
            SimMotor m = motors[i] = hardware.simMotor(names[i]);
            m.freeSpeed = 2800 * ticks[i] / own[i];
            m.ownFreeSpeed = 2800;
            m.timeConstant = in(0.05, 0.2);
            m.friction = in(0.02, 0.08);
            m.delay = in(0.01, 0.028);
            m.lowestTicks = (LOWEST[i] - (i == 2 ? BEYOND[i] : 0)) * ticks[i];
            m.highestTicks = (HIGHEST[i] + BEYOND[i]) * ticks[i];
        }
        motors[0].pull = in(0, 0.25);
        motors[1].pull = in(0.05, 0.25);
        motors[1].turnsLikeAnArm(ticks[1], 0);
        motors[1].moveTo(LOWEST[1] * ticks[1]);
        hardware.motor("helper");
        helper = hardware.simMotor("helper");
        helper.joinShaft(motors[0], false);
        helper.delay = motors[0].delay;
        robot = new Robot(ticks);
    }

    private double in(double low, double high) {
        return low + (high - low) * random.nextDouble();
    }

    private double place(int i) {
        return motors[i].truePosition() / ticks[i];
    }

    private void loopOnce() {
        robot.loop();
        hardware.advance(0.001 * (6 + random.nextInt(9)));
    }

    private void loops(int count) {
        for (int i = 0; i < count; i++) loopOnce();
    }

    /** Somewhere else for each of them. */
    private double[] somewhere() {
        double[] goals = new double[3];
        for (int i = 0; i < 3; i++) {
            do goals[i] = in(LOWEST[i] + BEYOND[i], HIGHEST[i]);
            while (Math.abs(goals[i] - place(i)) < 0.1 * (HIGHEST[i] - LOWEST[i]));
        }
        return goals;
    }

    private Command[] start(double... goals) {
        Command[] moves = new Command[3];
        for (int i = 0; i < 3; i++) robot.run(moves[i] = robot.all[i].to(goals[i]));
        return moves;
    }

    /** Watches what each of them does on its way. It has so many seconds for that, and may be so many times its tolerance off at the end. */
    private void arrive(String about, Command[] moves, double seconds, double tolerances, double... goals) {
        double[] speed = new double[3];
        double began = hardware.sim.seconds();
        boolean goesOn = true;
        while (goesOn) {
            loopOnce();
            goesOn = false;
            for (int i = 0; i < 3; i++) {
                String which = about + ", " + robot.all[i].name() + " to " + goals[i];
                double free = motors[i].freeSpeed / ticks[i], now = motors[i].trueSpeed() / ticks[i];
                boolean atItsEnd = motors[i].truePosition() == motors[i].highestTicks || motors[i].truePosition() == motors[i].lowestTicks;
                if (atItsEnd) assertEquals(which + " runs into its end", 0, speed[i], 0.35 * free);
                speed[i] = now;
                goesOn |= robot.scheduler().isRunning(moves[i]);
            }
            assertTrue(about + " takes forever", hardware.sim.seconds() - began < seconds);
        }
        loops(30);
        for (int i = 0; i < 3; i++) assertEquals(about + ", " + robot.all[i].name(), goals[i], place(i), tolerances * TOLERANCE[i]);
    }

    private void go(String about, double... goals) {
        arrive(about, start(goals), 4, 1.5, goals);
    }

    /** Whether each of them says something that begins like this after its name, or nothing. */
    private void assertSays(String about, String text) {
        for (PositionMotor each : robot.all) {
            String problem = each.problem();
            if (text == null) assertNull(about + ": " + problem, problem);
            else assertTrue(about + ": " + problem, problem != null && problem.startsWith(each.name() + "'s " + text));
        }
    }

    @Test
    public void reachTheirGoalsWithAnyEncoder() {
        for (int day = 0; day < 40; day++) {
            boolean throughBore = day % 4 != 0;
            build(throughBore);
            if (day % 2 == 0) { // somebody has written down how heavy they are
                robot.lift.gravity(0.9 * motors[0].pull);
                robot.arm.armGravity(1.1 * motors[1].pull);
            }
            robot.connect(hardware);
            String about = "day " + day + (throughBore ? ", Through Bore" : "");
            for (int k = 0; k < 4; k++) go(about + ", move " + k, somewhere());
            assertSays(about, null);
        }
    }

    /** A game piece, another robot or a hand is in their way at first. What they learn from that is not as good, so they get more time. */
    @Test
    public void goOnceTheirWayIsFree() {
        for (int day = 0; day < 40; day++) {
            boolean throughBore = day % 2 == 0;
            build(throughBore);
            robot.connect(hardware);
            String about = "day " + day + (throughBore ? ", Through Bore" : "");
            double[] low = new double[3], high = new double[3], goals = somewhere();
            for (int i = 0; i < 3; i++) {
                double here = motors[i].truePosition(), play = in(0, 1) * TOLERANCE[i] * ticks[i];
                low[i] = motors[i].lowestTicks;
                high[i] = motors[i].highestTicks;
                motors[i].lowestTicks = Math.max(low[i], here - play);
                motors[i].highestTicks = here + play;
            }
            Command[] moves = start(goals);
            double until = hardware.sim.seconds() + in(0.1, 1.2);
            while (hardware.sim.seconds() < until) loopOnce();
            for (int i = 0; i < 3; i++) {
                motors[i].lowestTicks = low[i];
                motors[i].highestTicks = high[i];
            }
            arrive(about, moves, 6, 3, goals);
            goals = somewhere();
            arrive(about + ", next move", start(goals), 6, 3, goals);
            assertSays(about, null);
        }
    }

    /** Nothing has to move for that, so there is no first push either. */
    @Test
    public void areWhereTheyShouldBeAlready() {
        build(true);
        robot.connect(hardware);
        Command[] moves = start(LOWEST[0], LOWEST[1], 0);
        loops(3);
        for (int i = 0; i < 3; i++) {
            assertFalse(robot.all[i].name(), robot.scheduler().isRunning(moves[i]));
            assertEquals(robot.all[i].name(), i < 2 ? LOWEST[i] : 0, place(i), 0.1);
        }
    }

    /** The driver touches the stick, and has let go of it before anything could move. */
    @Test
    public void copeWithAStickThatIsOnlyTouched() {
        for (int day = 0; day < 10; day++) {
            build(day % 2 == 0);
            robot.connect(hardware);
            for (PositionMotor each : robot.all) robot.run(each.manual(() -> 0.5));
            loops(1 + day / 4);
            robot.scheduler().cancelAll();
            loops(40);
            for (int i = 0; i < 3; i++) assertEquals("day " + day, place(i), robot.all[i].position(), 0.2);
            go("day " + day, 20, 70, -90);
            assertSays("day " + day, null);
        }
    }

    /** Only the encoder could say how fast they are, so without it they stop. */
    @Test
    public void doNotRunAwayWithoutTheirEncoder() {
        for (boolean throughBore : new boolean[] {false, true}) {
            build(throughBore);
            for (SimMotor m : motors) m.encoderOff = true;
            robot.connect(hardware);
            Command[] moves = start(20, 70, -90);
            double until = hardware.sim.seconds() + 0.6;
            while (hardware.sim.seconds() < until) loopOnce();
            assertSays("Through Bore " + throughBore, "encoder does not count. Check its cable.");
            for (Command each : moves) assertFalse("an autonomous goes on", robot.scheduler().isRunning(each));
            loops(300);
            for (int i = 0; i < 3; i++) {
                double moved = Math.abs(place(i) - (i < 2 ? LOWEST[i] : 0)) / (HIGHEST[i] - LOWEST[i]);
                assertTrue(robot.all[i].name() + " has gone " + moved + " of its way", moved < 0.7);
            }
        }
    }

    @Test
    public void turnAnEncoderAroundThatCountsTheWrongWay() {
        for (int day = 0; day < 10; day++) {
            boolean throughBore = day % 2 == 0;
            build(throughBore);
            for (SimMotor m : motors) m.countsBackward = true;
            robot.connect(hardware);
            go("day " + day, 20, 70, -90);
            go("day " + day + ", and back", 5, 10, 60);
            assertSays("day " + day, "encoder counts down when its motor pushes up");
        }
    }

    @Test
    public void sayWhenTheirMotorsGetNoPower() {
        for (boolean throughBore : new boolean[] {false, true}) {
            build(throughBore);
            for (SimMotor m : motors) m.powerOff = true;
            helper.powerOff = true;
            robot.connect(hardware);
            start(20, 70, -90);
            loops(60);
            assertSays("Through Bore " + throughBore, "motor gets no power. Check its cable.");
            // Somebody plugs them in again.
            for (SimMotor m : motors) m.powerOff = false;
            helper.powerOff = false;
            loops(100);
            go("Through Bore " + throughBore, 10, 30, -40);
            assertSays("Through Bore " + throughBore, "motor got no power for a moment. Check its cable.");
        }
    }

    /** The lift has two motors on its shaft. With one of them it still goes up, so nobody would notice. */
    @Test
    public void nameTheOneMotorWithoutPower() {
        for (int day = 0; day < 10; day++) {
            boolean first = day % 2 == 0;
            build(day % 4 < 2);
            motors[0].pull = 0.15; // so it has to push hard
            SimMotor dead = first ? motors[0] : helper;
            String motor = "lift's motor \"" + (first ? "lift" : "helper") + "\" ";
            dead.powerOff = true;
            robot.connect(hardware);
            robot.run(robot.lift.manual(() -> 1));
            loops(50);
            assertEquals("day " + day, motor + "gets no power. Check its cable. Until then lift is weaker.", robot.lift.problem());
            dead.powerOff = false;
            motors[0].highestTicks = motors[0].truePosition(); // something holds it, so it goes on pushing hard
            loops(400); // it looks again every 3 seconds
            assertEquals("day " + day, motor + "got no power for a moment. Check its cable.", robot.lift.problem());
        }
    }
}
