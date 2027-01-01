package io.github.rejatkrishnan.lodestar.mechanism;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.SlowHub;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.dashboard.View;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.sim.SimMotor;
import java.util.Map;
import java.util.Random;
import java.util.function.DoubleConsumer;
import org.junit.Before;
import org.junit.Test;

/** Tunes simulated mechanisms the way a person would, with the motors and encoders wired backward. */
public class MechanismTuningTest {
    private static final class Robot extends LodestarRobot {
        final PositionMotor lift = add(PositionMotor.lift("lift", "lift2"));
        final PositionMotor arm = add(PositionMotor.arm("arm"));
        final PositionMotor turret = add(PositionMotor.turret("turret"));
        final Flywheel wheel = add(new Flywheel("wheel", "wheel2"));

        Robot() {
            motors("a", "b", "c", "d");
            pinpoint("p", OdometryPod.GOBILDA_4_BAR);
            hideDashboard();
        }
    }

    private final Random uneven = new Random(7);
    private int quickestLoop = 7; // milliseconds
    private boolean pauses = true;
    private SimHardware hardware;
    private Robot robot;

    @Before
    public void build() {
        hardware = new SimHardware(new SimConfig(), 1);
        robot = new Robot();
        robot.connect(hardware);
        SimMotor lift = hardware.simMotor("lift");
        lift.mountedBackward = true;
        lift.lowestTicks = 0;
        lift.highestTicks = 2700;
        lift.pull = 0.12;
        lift.friction = 0.05;
        hardware.simMotor("lift2").joinShaft(lift, false);
        SimMotor arm = hardware.simMotor("arm"); // its ticks go up when the arm goes down
        arm.turnsLikeAnArm(-6, 0);
        arm.lowestTicks = -660;
        arm.highestTicks = 180;
        arm.pull = -0.2;
        arm.friction = 0.04;
        arm.timeConstant = 0.12;
        SimMotor wheel = hardware.simMotor("wheel");
        wheel.mountedBackward = true;
        wheel.timeConstant = 0.6;
        hardware.simMotor("wheel2").joinShaft(wheel, false);
    }

    /** To a hub that takes its time to read the encoders. */
    private void connectSlowly() {
        SlowHub hub = new SlowHub(hardware);
        hub.readEncodersSlowly();
        robot.connect(hub.hardware);
    }

    /** One loop of a real hub: each takes a different time, and now and then Android pauses the program. */
    private void loopOnce() {
        robot.loop();
        double pause = uneven.nextInt(100) == 0 && pauses ? 0.05 : 0;
        hardware.advance(0.001 * (quickestLoop + uneven.nextInt(11)) + pause);
    }

    /** Moves the mechanism by hand to each place in turn, and presses A when the screen asks. */
    private class Person extends TuningConsole {
        final SimMotor hand;
        final double[] places;
        int next;
        int looked;
        String title = "";

        Person(SimMotor hand, double... places) {
            this.hand = hand;
            this.places = places;
        }

        @Override
        public Keys loop(String... lines) {
            loopOnce();
            if (!lines[0].equals(title)) {
                title = lines[0];
                looked = 0;
                if (title.contains("show it")) next++;
            }
            looked++;
            Keys k = new Keys();
            if (title.contains("show it")) hand.moveTo(places[next - 1]);
            boolean asksDirection = lines.length > 2 && lines[2].contains("way that launches");
            if (asksDirection && looked == 30 && hand.truePosition() < 0) k.no = true;
            else k.yes = looked == 40;
            if (looked > 80) looked = 0;
            return k;
        }

        @Override
        public double seconds() {
            return hardware.clock().seconds();
        }
    }

    private void restart(String name, Map<String, Double> numbers) {
        hardware.saveCalibration(RobotCalibration.untuned().withMechanism(name, numbers));
    }

    @Test
    public void tunesALiftWithTwoMotors() {
        Map<String, Double> t = robot.lift.doTune(new Person(hardware.simMotor("lift"), 0, 2640, 0));
        assertEquals(132, t.get("ticksPerUnit"), 0.5);
        assertEquals(1.44, t.get("kG"), 0.2);
        robot.lift.aim(15);
        for (int i = 0; i < 200; i++) {
            loopOnce();
        }
        assertEquals(15 * 132, hardware.simMotor("lift").truePosition(), 60);
    }

    /** Whatever it measures while its hub has no power is wrong. It says what to check, lets go of the lift, and works the next time. */
    @Test
    public void stopsWhenTheHubFails() {
        hardware.expansionHub.plugIn("lift", "lift2");
        robot.connect(hardware);
        SimMotor lift = hardware.simMotor("lift");
        for (double at : new double[] {2, 6, 10, 14}) {
            double began = hardware.sim.seconds();
            try {
                robot.lift.doTune(new Person(lift, 0, 2640, 0) {
                    boolean failed;

                    @Override
                    public Keys loop(String... lines) {
                        if (!failed && hardware.sim.seconds() - began > at) {
                            hardware.expansionHub.losePower(0.05);
                            failed = true;
                        }
                        return super.loop(lines);
                    }
                });
                fail("it should have stopped");
            } catch (TuningConsole.Problem e) {
                assertEquals("Expansion Hub 2 had no power for a moment. Check its power cable and the battery. Then tune again.",
                        e.getMessage());
                assertEquals("after " + at + " s, it stopped", at, hardware.sim.seconds() - began, 0.4);
            }
            for (int i = 0; i < 100; i++) loopOnce();
            assertEquals("it has let go of the lift", 0, robot.lift.load(), 0);
            assertEquals(0, lift.trueSpeed(), 1);
        }
        assertEquals(132, robot.lift.doTune(new Person(lift, 0, 2640, 0)).get("ticksPerUnit"), 0.5);
    }

    /** A lift that moves by itself for the first time may pull its cable off. Its encoder then stands still, and nobody sees where its ends are. */
    @Test
    public void stopsPushingOnceItsEncoderIsSilent() {
        SimMotor lift = hardware.simMotor("lift");
        for (double at : new double[] {0.5, 1, 1.5, 2, 3, 4, 5, 6}) {
            String said = whileItIsTuned(0, seconds -> lift.encoderOff = seconds > at);
            assertTrue("after " + at + " s: " + said, said.contains("although its motor pushed"));
            assertTrue(said, said.contains("the cable of its encoder."));
            assertTrue("after " + at + " s, it was pushed against its end for " + pushed + " s", pushed < 3);
        }
    }

    @Test
    public void stopsPushingAgainstWhateverIsInItsWay() {
        SimMotor lift = hardware.simMotor("lift");
        String said = whileItIsTuned(0, seconds -> lift.highestTicks = seconds > 0 ? 1320 : 2700);
        assertTrue(said, said.startsWith("It stopped at 10.0, although its motor pushed. Check that nothing is in its way there,"));
        assertTrue("for " + pushed + " s", pushed < 1.5);
        lift.highestTicks = 2700;
        lift.friction = 0.15; // it doesn't sink by itself
        said = whileItIsTuned(2640, seconds -> lift.lowestTicks = seconds > 0 ? 1320 : 0);
        assertTrue(said, said.startsWith("It stopped at 10.0, although its motor pushed. Check that nothing is in its way there,"));
        assertTrue("for " + pushed + " s", pushed < 1.5);
    }

    /** If it is up when the tuning begins, it has to go down first. */
    @Test
    public void stopsPushingItDownOnceItsEncoderIsSilent() {
        SimMotor lift = hardware.simMotor("lift");
        lift.friction = 0.15; // it doesn't sink by itself
        for (double at : new double[] {0.3, 0.6, 0.9, 1.2}) {
            String said = whileItIsTuned(2640, seconds -> lift.encoderOff = seconds > at);
            assertTrue("after " + at + " s: " + said, said.contains("although its motor pushed"));
            assertTrue("after " + at + " s, it was pushed against its end for " + pushed + " s", pushed < 3);
        }
    }

    /** With stiff gears, it needs a lot of volts before it goes down. That takes longer than something in its way may hold it. */
    @Test
    public void aStiffLiftMayBeUpWhenItsTuningBegins() {
        SimMotor lift = hardware.simMotor("lift");
        lift.friction = 0.5;
        lift.moveTo(2640);
        robot.lift.doTune(new Person(lift, 0, 2640, 2640));
        robot.lift.aim(5);
        for (int i = 0; i < 400; i++) loopOnce();
        assertEquals(5, lift.truePosition() / 132, 0.2);
    }

    private double pushed; // for how many seconds it was pushed hard and did not move, although it had to

    /** Tunes the lift while something goes wrong. That hears for how long the lift has moved up and down by itself. Returns what the tuner says. */
    private String whileItIsTuned(double begins, DoubleConsumer goesWrong) {
        SimMotor lift = hardware.simMotor("lift");
        lift.encoderOff = false;
        lift.moveTo(begins);
        for (int i = 0; i < 20; i++) loopOnce();
        pushed = 0;
        return assertThrows(TuningConsole.Problem.class, () -> robot.lift.doTune(new Person(lift, 0, 2640, begins) {
            double began = Double.NaN;

            @Override
            public Keys loop(String... lines) {
                double before = hardware.sim.seconds();
                if (Double.isNaN(began) && (lines[2].startsWith("Measuring") || lines[2].startsWith("Going down"))) began = before;
                goesWrong.accept(before - began);
                Keys k = super.loop(lines);
                boolean stands = Math.abs(lift.trueSpeed()) < 20 && lift.amps() > 0.5 * lift.stalledAmps;
                if (before >= began && stands) pushed += hardware.sim.seconds() - before;
                return k;
            }
        })).getMessage();
    }

    /** Also on a hub that is busy with many other devices. */
    @Test
    public void stopsWithoutSwingingPast() {
        quickestLoop = 25;
        robot.lift.doTune(new Person(hardware.simMotor("lift"), 0, 2640, 0));
        double highest = 0;
        for (int i = 0; i < 400; i++) {
            if (i % 100 == 0) robot.lift.aim(i % 200 == 0 ? 15 : 3);
            loopOnce();
            highest = Math.max(highest, hardware.simMotor("lift").truePosition() / 132);
        }
        assertEquals(15, highest, 0.15);
    }

    @Test
    public void tunesAnArmAgainstGravity() {
        Map<String, Double> t =
                robot.arm.doTune(new Person(hardware.simMotor("arm"), 0, -540, 120, -600, 120));
        assertEquals(6, t.get("ticksPerUnit"), 0.05);
        assertEquals(-20, t.get("low"), 0.5);
        assertEquals(100, t.get("high"), 0.5);
        assertEquals(2.4, t.get("kG"), 0.3);
    }

    /** They decide how quickly it may correct a mistake, and how hard it pushes to speed up and to brake. */
    @Test
    public void measuresReactionTimeAndGearsAndWhereTheWeightSits() {
        for (double delay : new double[] {0.006, 0.02, 0.035}) {
            build();
            SimMotor arm = hardware.simMotor("arm");
            arm.delay = delay;
            arm.gearLoss = 0.04 + 6 * delay;
            arm.turnsLikeAnArm(-6, 15); // its heavy end is 15 degrees higher than the line that the team calls level
            Map<String, Double> t = robot.arm.doTune(new Person(arm, 0, -540, 120, -600, 120));
            String when = "with a delay of " + delay;
            assertEquals(when, delay, t.get("delay"), 0.004);
            assertEquals(when, arm.gearLoss, t.get("loss"), 0.05);
            assertEquals(when, 15, t.get("tilt"), 3);
            assertEquals(when, 2.4, t.get("kG"), 0.15);
            double kV = 12 * 6 / arm.freeSpeed;
            assertEquals(when, 1, t.get("kV") / kV, 0.05);
            assertEquals(when, 1, t.get("kA") / (kV * arm.timeConstant), 0.08);
        }
    }

    /** A heavy load sinks while the tuner looks for the directions of the motors, and it could drop after that. */
    @Test
    public void tunesALiftThatStartsAtTheTop() {
        for (double friction : new double[] {0.04, 0.12}) {
            build();
            SimMotor lift = hardware.simMotor("lift");
            lift.pull = 0.3;
            lift.friction = friction;
            double[] fastest = {0};
            Map<String, Double> t = robot.lift.doTune(new Person(lift, 0, 2640, 2640) {
                @Override
                public Keys loop(String... lines) {
                    if (lines[0].contains("part 2") && !lines[2].contains("Measuring")) {
                        fastest[0] = Math.max(fastest[0], Math.abs(lift.trueSpeed()) / lift.freeSpeed);
                    }
                    return super.loop(lines);
                }
            });
            assertEquals(3.6, t.get("kG"), 0.3);
            assertTrue("it dropped at " + fastest[0], fastest[0] < 0.8);
            robot.lift.aim(15);
            for (int i = 0; i < 200; i++) loopOnce();
            assertEquals(15 * 132, lift.truePosition(), 60);
        }
    }

    /** Its gears and its limits are written in the code, and nothing else. Its speed then comes from its motor. */
    @Test
    public void movesCalmlyBeforeAnybodyTunesIt() {
        for (double pull : new double[] {-0.05, -0.2}) {
            build();
            robot = new Robot();
            robot.arm.ticksPerUnit(6).reversed().limits(-20, 100);
            robot.turret.ticksPerUnit(8).limits(-150, 150);
            robot.connect(hardware);
            SimMotor arm = hardware.simMotor("arm"), turret = hardware.simMotor("turret");
            arm.pull = pull;
            View now = new View();
            int swings = 0;
            double latest = 0;
            for (double goal : new double[] {80, 10}) {
                robot.arm.aim(goal);
                robot.turret.aim(goal - 45);
                for (int i = 0; i < 250; i++) {
                    loopOnce();
                    robot.arm.doView(now);
                    if (Math.abs(now.power) < 0.3) continue;
                    if (now.power * latest < 0) swings++;
                    latest = now.power;
                }
                assertEquals("pull " + pull, goal, arm.truePosition() / -6, 3);
                assertEquals(goal - 45, turret.truePosition() / 8, 2);
            }
            assertTrue("its power changed sides " + swings + " times", swings < 6);
        }
    }

    /** Past straight up, gravity pulls the arm along instead of holding it back. */
    @Test
    public void tunesAnArmThatSwingsOverTheTop() {
        SimMotor arm = hardware.simMotor("arm");
        arm.lowestTicks = -1206;
        Map<String, Double> t = robot.arm.doTune(new Person(arm, 0, -540, 120, -1200, 120));
        assertEquals(200, t.get("high"), 0.5);
        assertEquals(2.4, t.get("kG"), 0.3);
        double highest = 0;
        for (double goal : new double[] {80, 160, 10}) {
            double from = arm.truePosition() / -6, past = 0;
            robot.arm.aim(goal);
            for (int i = 0; i < 250; i++) {
                loopOnce();
                past = Math.max(past, Math.signum(goal - from) * (arm.truePosition() / -6 - goal));
            }
            assertEquals(goal, arm.truePosition() / -6, 1);
            highest = Math.max(highest, past);
        }
        assertTrue("it went past by " + highest, highest < 5); // in a pause of 50 ms it can move by 15 degrees
    }

    @Test
    public void aTurretStopsWithoutSwingingPast() {
        double past = degreesPast();
        assertTrue("it went past by " + past, past < 1.5);
    }

    /** The answer of a hub can be several milliseconds old, in which a quick turret turns a degree or more. */
    @Test
    public void aTurretStopsOnAHubThatAnswersLate() {
        pauses = false; // so that only this counts
        robot = new Robot();
        connectSlowly();
        double past = degreesPast();
        assertTrue("it went past by " + past, past < 1.5);
    }

    /** Tunes a quick turret, and turns it back and forth. */
    private double degreesPast() {
        quickestLoop = 3;
        SimMotor turret = hardware.simMotor("turret");
        turret.timeConstant = 0.05;
        turret.friction = 0.03;
        turret.delay = 0.025;
        turret.lowestTicks = -1200;
        turret.highestTicks = 1200;
        robot.turret.doTune(new Person(turret, 0, 720, -1150, 1150, 0));
        double past = 0;
        for (double goal : new double[] {60, -45, 0}) {
            double way = Math.signum(goal - turret.truePosition() / 8);
            robot.turret.aim(goal);
            for (int i = 0; i < 300; i++) {
                loopOnce();
                past = Math.max(past, way * (turret.truePosition() / 8 - goal));
            }
        }
        return past;
    }

    /** A simulated robot that only knows the tuning has mechanisms like the ones that were tuned. */
    @Test
    public void simulatedMechanismsMoveLikeTheTunedOnes() {
        SimMotor lift = hardware.simMotor("lift"), arm = hardware.simMotor("arm"), wheel = hardware.simMotor("wheel");
        lift.timeConstant = 0.09;
        arm.turnsLikeAnArm(-6, 15);
        arm.delay = 0.03;
        RobotCalibration tuned = RobotCalibration.untuned()
                .withMechanism("lift", robot.lift.doTune(new Person(lift, 0, 2640, 0)))
                .withMechanism("arm", robot.arm.doTune(new Person(arm, 0, -540, 120, -600, 120)))
                .withMechanism("wheel", robot.wheel.doTune(new Person(wheel)));
        SimHardware other = new SimHardware(new SimConfig(), 2);
        Robot like = new Robot();
        hardware.saveCalibration(tuned);
        other.saveCalibration(tuned);
        arm.moveTo(120);
        wheel.moveTo(0);
        robot = new Robot();
        robot.connect(hardware);
        like.connect(other);
        other.matchMechanisms(like);
        SimMotor[] same = {other.simMotor("lift"), other.simMotor("arm"), other.simMotor("wheel")};
        for (double share : new double[] {0.8, 0.1, 0.5}) {
            for (Robot each : new Robot[] {robot, like}) {
                each.lift.aim(20 * share);
                each.arm.aim(100 * share);
                each.wheel.set(4000 * share);
            }
            for (int i = 0; i < 150; i++) {
                robot.loop();
                hardware.advance(0.010);
                like.loop();
                other.advance(0.010);
                String when = 10 * i + " ms on the way to " + share + " of everything";
                assertEquals(when, lift.truePosition() / 132, same[0].truePosition() / 132, 0.5);
                assertEquals(when, arm.truePosition() / -6, -20 + same[1].truePosition() / 6, 3);
                assertEquals(when, lift.trueSpeed() / 132, same[0].trueSpeed() / 132, 4);
                assertEquals(when, Math.abs(wheel.trueSpeed()) / 28 * 60, Math.abs(same[2].trueSpeed()) / 28 * 60, 250);
            }
        }
    }

    /** A program that also looks through a camera may have only 20 loops in a second. The tuning was done with a hundred. */
    @Test
    public void staysCalmInAProgramWithSlowLoops() {
        SimMotor arm = hardware.simMotor("arm"), lift = hardware.simMotor("lift");
        robot.arm.doTune(new Person(arm, 0, -540, 120, -600, 120));
        robot.lift.doTune(new Person(lift, 0, 2640, 0));
        quickestLoop = 45;
        pauses = false;
        View now = new View();
        double past = 0;
        for (double share : new double[] {0.8, 0.1, 0.8}) {
            double angle = 100 * share, height = 20 * share, way = Math.signum(share - 0.5);
            robot.arm.aim(angle);
            robot.lift.aim(height);
            int turns = 0;
            double before = 0, latest = 0;
            for (int i = 0; i < 60; i++) {
                loopOnce();
                past = Math.max(past, way * (arm.truePosition() / -6 - angle));
                robot.arm.doView(now);
                if ((now.power - latest) * (latest - before) < 0 && Math.abs(now.power - latest) > 0.05) turns++;
                before = latest;
                latest = now.power;
            }
            assertEquals(angle, arm.truePosition() / -6, 1);
            assertEquals(height, lift.truePosition() / 132, 0.15);
            assertTrue("the power of the arm turned around " + turns + " times", turns < 14);
        }
        assertTrue("it went past by " + past, past < 2);
    }

    /** Someone moved the lift before INIT, so its 0 is somewhere in the middle. */
    @Test
    public void findsTheBottomFromAnywhere() {
        for (double pull : new double[] {0.05, 0.3}) {
            for (double height : new double[] {0, 1, 15}) {
                hardware = new SimHardware(new SimConfig(), 1);
                robot = new Robot();
                robot.lift.ticksPerUnit(132).limits(0, 20).speed(10, 60).gravity(pull);
                robot.connect(hardware);
                SimMotor motor = hardware.simMotor("lift");
                motor.lowestTicks = -height * 132;
                motor.highestTicks = (20 - height) * 132;
                motor.pull = pull;
                motor.friction = 0.04;
                hardware.simMotor("lift2").joinShaft(motor, false);
                Command home = robot.lift.homeAgainstStop(-0.3, 0);
                robot.run(home);
                for (int i = 0; i < 600 && (i < 5 || home.isRunning()); i++) loopOnce();
                assertTrue(!home.isRunning());
                String which = "pull " + pull + ", from " + height;
                assertEquals(which, motor.lowestTicks, motor.truePosition(), 7);
                assertEquals(which, 0, robot.lift.position(), 0.05);
            }
        }
    }

    /** A motor that gets less power than it turns with coasts on a hub, and then a heavy lift would simply drop. */
    @Test
    public void aJoystickLowersAHeavyLiftSlowly() {
        for (boolean tuned : new boolean[] {false, true}) {
            hardware = new SimHardware(new SimConfig(), 1);
            robot = new Robot();
            PositionMotor lift = robot.lift.opposed(1);
            if (!tuned) lift.ticksPerUnit(132).limits(0, 20).speed(10, 60).gravity(0.3);
            robot.connect(hardware);
            SimMotor motor = hardware.simMotor("lift");
            motor.lowestTicks = 0;
            motor.highestTicks = 2700;
            motor.pull = 0.3;
            motor.friction = 0.04;
            hardware.simMotor("lift2").joinShaft(motor, true);
            pauses = true;
            if (tuned) lift.doTune(new Person(motor, 0, 2640, 0));
            pauses = false; // while the program stands still, the lift does fall
            motor.moveTo(2600);
            robot.run(lift.manual(() -> -0.3));
            double fastest = 0;
            for (int i = 0; i < 100; i++) {
                loopOnce();
                fastest = Math.max(fastest, -motor.trueSpeed() / motor.freeSpeed);
            }
            assertEquals(tuned ? "tuned" : "by hand", 0.3, fastest, 0.12);
        }
    }

    @Test
    public void tunesAFlywheel() {
        Map<String, Double> t = robot.wheel.doTune(new Person(hardware.simMotor("wheel")));
        assertEquals(6000, t.get("maxRpm"), 300);
        robot.wheel.set(3000);
        for (int i = 0; i < 300; i++) {
            loopOnce();
        }
        assertTrue(robot.wheel.ready());
        double before = hardware.simMotor("wheel").truePosition(), then = hardware.sim.seconds();
        for (int i = 0; i < 100; i++) {
            loopOnce();
        }
        double turns = (hardware.simMotor("wheel").truePosition() - before) / 28;
        assertEquals(3000, turns / (hardware.sim.seconds() - then) * 60, 30);
    }

    /** Friction alone would take several seconds. */
    @Test
    public void slowsTheLauncherDownQuickly() {
        robot.wheel.doTune(new Person(hardware.simMotor("wheel")));
        robot.wheel.set(3400);
        for (int i = 0; i < 300; i++) loopOnce();
        robot.wheel.set(2600);
        for (int i = 0; i < 60; i++) loopOnce();
        assertTrue(robot.wheel.ready());
        for (int i = 0; i < 200; i++) {
            loopOnce();
            assertEquals(2600, Math.abs(hardware.simMotor("wheel").trueSpeed()) / 28 * 60, 60);
        }
    }

    /** Android can stop the program for a moment. The wheel must not change its speed because of that. */
    @Test
    public void aPauseDoesNotSlowTheLauncher() {
        robot.wheel.doTune(new Person(hardware.simMotor("wheel")));
        robot.wheel.set(3000);
        for (int i = 0; i < 300; i++) loopOnce();
        robot.loop();
        hardware.advance(0.15);
        for (int i = 0; i < 60; i++) {
            loopOnce();
            assertEquals(3000, Math.abs(hardware.simMotor("wheel").ticksPerSecond()) / 28 * 60, 70);
        }
    }

    @Test
    public void namesTheMotorWhoseEncoderIsUnplugged() {
        SimMotor lift = hardware.simMotor("lift");
        try {
            robot.lift.doTune(new Person(lift, 0, 0, 0));
            fail("it should have stopped");
        } catch (TuningConsole.Problem e) {
            assertTrue(e.getMessage(), e.getMessage().contains("\"lift\""));
        }
    }

    @Test
    public void namesTheMotorThatDoesNotHelp() {
        hardware = new SimHardware(new SimConfig(), 1);
        robot = new Robot();
        robot.connect(hardware);
        SimMotor lift = hardware.simMotor("lift"); // and "lift2" turns nothing
        lift.lowestTicks = 0;
        lift.highestTicks = 2700;
        lift.pull = 0.12;
        try {
            robot.lift.doTune(new Person(lift, 0, 2640, 0));
            fail("it should have stopped");
        } catch (TuningConsole.Problem e) {
            assertTrue(e.getMessage(), e.getMessage().contains("\"lift2\""));
        }
    }

    /** Light and heavy, quick and sluggish, smooth and stiff, wired every way around. Half of the hubs answer late. */
    @Test
    public void tunesManyDifferentMechanisms() {
        Random random = new Random(1);
        for (int i = 0; i < 40; i++) { // with four mechanisms each
            hardware = new SimHardware(new SimConfig(), i);
            robot = new Robot();
            if (i % 2 == 0) robot.connect(hardware);
            else connectSlowly();
            SimMotor lift = any("lift", random, 0.03, 0.15, 0.12);
            lift.pull = between(random, 0.03, 0.32);
            lift.lowestTicks = 0;
            lift.highestTicks = between(random, 900, 5000);
            hardware.simMotor("lift2").joinShaft(lift, random.nextBoolean());
            SimMotor arm = any("arm", random, 0.05, 0.22, 0.10);
            double perDegree = between(random, 4, 16) * (random.nextBoolean() ? 1 : -1);
            arm.turnsLikeAnArm(perDegree, 0);
            arm.pull = Math.signum(perDegree) * between(random, 0.05, 0.32);
            arm.lowestTicks = Math.min(-26 * perDegree, 111 * perDegree);
            arm.highestTicks = Math.max(-26 * perDegree, 111 * perDegree);
            SimMotor turret = any("turret", random, 0.04, 0.2, 0.14);
            turret.lowestTicks = -between(random, 900, 2500);
            turret.highestTicks = between(random, 900, 2500);
            SimMotor wheel = any("wheel", random, 0.25, 1.4, 0.08);
            wheel.freeSpeed = 2800;
            hardware.simMotor("wheel2").joinShaft(wheel, random.nextBoolean());

            String which = "robot " + i;
            double top = lift.highestTicks;
            robot.lift.doTune(new Person(lift, 0, top, 0));
            robot.arm.doTune(new Person(arm, 0, 90 * perDegree, -25 * perDegree, 110 * perDegree, -25 * perDegree));
            robot.turret.doTune(new Person(turret, 0, 720, turret.lowestTicks, turret.highestTicks, 0));
            robot.wheel.doTune(new Person(wheel));
            robot.lift.aim(15);
            robot.arm.aim(60);
            robot.turret.aim(45);
            robot.wheel.set(3000);
            for (int k = 0; k < 600; k++) {
                loopOnce();
            }
            assertEquals(which, 15, lift.truePosition() / top * 20, 0.5);
            assertEquals(which, 60, arm.truePosition() / perDegree, 2);
            assertEquals(which, 45, turret.truePosition() / 8, 1.5);
            assertEquals(which, 3000, Math.abs(wheel.trueSpeed()) / 28 * 60, 30);
        }
    }

    private SimMotor any(String name, Random random, double quickest, double slowest, double stiffest) {
        SimMotor motor = hardware.simMotor(name);
        motor.mountedBackward = random.nextBoolean();
        motor.freeSpeed = between(random, 1400, 2800);
        motor.timeConstant = between(random, quickest, slowest);
        motor.friction = between(random, 0.02, stiffest);
        motor.delay = between(random, 0.004, 0.03);
        return motor;
    }

    private static double between(Random random, double low, double high) {
        return low + (high - low) * random.nextDouble();
    }
}
