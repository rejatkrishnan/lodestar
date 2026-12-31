package io.github.rejatkrishnan.lodestar;

import static io.github.rejatkrishnan.lodestar.command.Commands.run;
import static io.github.rejatkrishnan.lodestar.command.Commands.sequence;
import static io.github.rejatkrishnan.lodestar.command.Commands.together;
import static io.github.rejatkrishnan.lodestar.command.Commands.waitSeconds;
import static io.github.rejatkrishnan.lodestar.command.Commands.waitUntil;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.Gamepad;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.PositionMotor;
import io.github.rejatkrishnan.lodestar.mechanism.Positions;
import io.github.rejatkrishnan.lodestar.mechanism.Roller;
import io.github.rejatkrishnan.lodestar.mechanism.Sensor;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.sim.MemoryLogs;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Random;
import java.util.function.Function;
import org.junit.Test;

/** Most programs for driver control ask for the same thing in every loop, for as long as a button is held. That has to do the same as asking once. */
public class AskingInEveryLoopTest {
    private static final Pose START = Pose.of(-60, -40, 0);

    private static final class Robot extends LodestarRobot {
        final Roller intake = add(new Roller("intake"));
        final Flywheel launcher = add(new Flywheel("launcher").shot(30, 2000).shot(60, 3000));
        final PositionMotor lift = add(PositionMotor.lift("lift").ticksPerUnit(100).limits(0, 30));
        final PositionMotor turret = add(PositionMotor.turret("turret").ticksPerUnit(8).limits(-170, 170));
        final Positions claw = add(new Positions("claw").at("open", 0.2).at("closed", 0.6));
        final Sensor beam = add(new Sensor("beam")), bottom = add(new Sensor("bottom"));

        Robot() {
            motors("fl", "fr", "bl", "br");
            pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            size(17, 16);
            hideDashboard();
        }
    }

    /** One program that has pressed START. */
    private static final class Program {
        final SimHardware hardware = new SimHardware(new SimConfig(), 5);
        final Robot robot = new Robot();
        double now;

        Program() {
            TestRobot.restartApp(); // so that no lift knows anything from the last program
            hardware.saveCalibration(TestRobot.tunedOnce());
            hardware.logs = new MemoryLogs(2);
            robot.connect(hardware);
            hardware.matchMechanisms(robot);
            robot.drive.setPose(START);
            hardware.place(START);
            while (!robot.loopBeforeStart(true)) hardware.advance(0.01);
            robot.started(true);
        }

        void loops(double seconds, Runnable code) {
            for (double end = now + seconds; now < end - 1e-6; now += 0.01) {
                code.run();
                robot.loop();
                hardware.advance(0.01);
            }
        }

        /** All that the log says about its commands, without the times. */
        List<String> events() throws Exception {
            robot.close();
            List<String> all = new ArrayList<>();
            for (String line : hardware.logs.read(hardware.logs.names().get(0)).split("\n")) {
                int from = line.indexOf('"');
                if (from >= 0) all.add(line.substring(from));
            }
            return all;
        }
    }

    private enum How { ONCE, THE_SAME_COMMAND, A_NEW_ONE }

    /** Asks for a command in one of three ways, and says what came of it. */
    private static String ask(How how, double seconds, Function<Robot, Command> maker) throws Exception {
        Program p = new Program();
        Command[] last = {maker.apply(p.robot)};
        double[] took = {Double.NaN};
        StringBuilder orders = new StringBuilder();
        p.loops(seconds, () -> {
            if (how == How.A_NEW_ONE) last[0] = maker.apply(p.robot);
            if (p.now == 0 || how != How.ONCE) p.robot.run(last[0]);
            if (Double.isNaN(took[0]) && !last[0].isRunning()) took[0] = p.now;
            orders.append(p.robot.intake.status().charAt(0)).append(p.robot.launcher.ready() ? 'r' : '-').append(p.robot.drive.isBusy() ? 'b' : '-');
        });
        String end = p.hardware.truePose() + ", lift " + p.robot.lift.position() + ", turret " + p.robot.turret.position() + ", claw "
                + p.robot.claw.position() + ", launcher " + p.robot.launcher.rpm() + ", took " + took[0] + ", " + orders + p.robot.problems();
        return end + p.events();
    }

    private static void doesTheSame(double seconds, Function<Robot, Command> maker) throws Exception {
        String once = ask(How.ONCE, seconds, maker);
        assertEquals(once, ask(How.THE_SAME_COMMAND, seconds, maker));
        assertEquals(once, ask(How.A_NEW_ONE, seconds, maker));
    }

    @Test
    public void drivesAsUsual() throws Exception {
        Path bend = Path.from(START).curveTo(-10, -40, -10, 0).turnTo(90).build();
        Path corners = Path.from(START).lineTo(-10, -40).lineTo(-10, 0).lineTo(-50, 0).build();
        doesTheSame(5, r -> r.drive.follow(bend));
        doesTheSame(5, r -> r.drive.follow(corners));
        doesTheSame(5, r -> r.drive.follow(Path.from(START).lineTo(-10, -40).lineTo(-10, 0).lineTo(-50, 0).build()));
        doesTheSame(5, r -> r.drive.follow(corners).timeout(4));
        doesTheSame(5, r -> r.drive.follow(corners).timeout(2));
        doesTheSame(5, r -> r.drive.follow(corners).until(() -> r.pose().y > -20));
        doesTheSame(5, r -> r.drive.follow(corners).with(r.intake.in(), r.launcher.spin(2500)));
        doesTheSame(4, r -> r.drive.goTo(-20, -20, 90));
        doesTheSame(5, r -> r.drive.findWayTo(44, -12.75, 180));
        doesTheSame(1, r -> r.drive.findWayTo(0, 0, 0)); // the HIVE stands there
        doesTheSame(3, r -> r.drive.turnTo(135));
        doesTheSame(3, r -> r.drive.face(new Vec2(0, 0)));
        doesTheSame(3, r -> r.drive.holdPosition());
        doesTheSame(4, r -> r.drive.squareUp());
    }

    @Test
    public void movesMechanismsAsUsual() throws Exception {
        doesTheSame(2, r -> r.intake.in());
        doesTheSame(2, r -> r.intake.spin(-0.5));
        doesTheSame(2, r -> r.intake.out().until(() -> r.lift.position() < 1));
        doesTheSame(2, r -> r.launcher.spinUp(2800));
        doesTheSame(2, r -> r.launcher.trackDistance(() -> 45));
        doesTheSame(2, r -> r.launcher.brake());
        doesTheSame(3, r -> r.lift.to(18));
        doesTheSame(3, r -> r.lift.manual(() -> 0.4));
        doesTheSame(3, r -> r.turret.follow(() -> 60 * Math.sin(r.pose().x)));
        doesTheSame(1, r -> r.claw.to("closed"));
        doesTheSame(3, r -> r.lift.homeAgainstStop(-0.2, 0));
        doesTheSame(3, r -> r.lift.homeAt(r.bottom, -0.2, 0));
        doesTheSame(2, r -> r.intake.in().until(r.beam::sees));
    }

    @Test
    public void doesWholeSequencesOnlyOnce() throws Exception {
        Path there = Path.from(START).lineTo(-10, -40).build(), on = Path.after(there).lineTo(-10, 0).lineTo(-50, 0).build();
        doesTheSame(6, r -> sequence(r.drive.follow(there), r.drive.follow(on), r.claw.to("open")));
        doesTheSame(5, r -> sequence(r.launcher.spinUp(2800), waitUntil(r.launcher::ready).timeout(1), r.intake.in().timeout(0.5)).named("launch"));
        doesTheSame(3, r -> together(r.lift.to(10), r.claw.to("closed").then(waitSeconds(0.2)), r.turret.to(40)));
    }

    /** The code of a team can't be compared. But a team that keeps such a command in a variable asks for the same one again. */
    @Test
    public void aCommandWithOwnCodeInAVariable() throws Exception {
        for (How how : How.values()) {
            if (how == How.A_NEW_ONE) continue;
            int[] did = {0};
            Path path = Path.from(START).lineTo(-10, -40).doAt(0.5, run(() -> did[0]++)).lineTo(-10, 0).build();
            Command[] all = {null};
            ask(how, 5, r -> all[0] = sequence(r.drive.follow(path), run(() -> did[0] += 100)));
            assertEquals(how.toString(), 101, did[0]);
            assertFalse(all[0].isRunning());
        }
    }

    /** Random commands inside of each other. All that is random is where they come from: they are made in the same way every time. */
    @Test
    public void doesTheSameWithAnything() throws Exception {
        for (int day = 0; day < 40; day++) {
            long seed = 1000 + 77 * day;
            doesTheSame(5, r -> new Anything(r, new Random(seed)).command());
        }
    }

    private static final class Anything {
        final Robot r;
        final Random random;
        final List<Integer> free = new ArrayList<>(); // mechanisms that nothing else at the same time uses

        Anything(Robot r, Random random) {
            this.r = r;
            this.random = random;
            for (int i = 0; i < 100; i++) random.nextInt();
            for (int i = 0; i < 6; i++) free.add(i);
            Collections.shuffle(free, random);
        }

        /** As a step of something else. Alone, an intake with a time limit would go on for as long as somebody asks for it. */
        Command command() {
            return sequence(any(3));
        }

        private Command any(int deep) {
            if (deep == 0 || free.size() < 2) return one();
            int kind = random.nextInt(8);
            if (kind == 0) return one();
            if (kind == 1) return any(deep - 1).timeout(0.5 + 3 * random.nextDouble());
            if (kind == 2) {
                double height = 20 * random.nextDouble();
                return any(deep - 1).until(() -> r.lift.position() > height);
            }
            if (kind == 3) return sequence(any(deep - 1), waitSeconds(random.nextInt(3) * 0.1));
            List<Integer> all = new ArrayList<>(free), one = new ArrayList<>(all.subList(0, all.size() / 2)), other = new ArrayList<>(all);
            other.removeAll(one);
            if (kind == 4) return sequence(any(deep - 1), any(deep - 1), any(deep - 1));
            use(one);
            Command first = any(deep - 1);
            use(other);
            Command second = any(deep - 1);
            use(all);
            return kind == 5 ? together(first, second) : first.with(second);
        }

        private void use(List<Integer> these) {
            free.clear();
            free.addAll(these);
        }

        private Command one() {
            int kind = random.nextInt(3), which = free.get(random.nextInt(free.size()));
            double much = random.nextDouble();
            if (which == 0) return kind == 0 ? r.intake.in() : kind == 1 ? r.intake.out() : r.intake.spin(much);
            if (which == 1 && kind == 1) return much < 0.5 ? r.launcher.off() : r.launcher.brake();
            if (which == 1) return kind == 0 ? r.launcher.spinUp(1500 + 2000 * much) : r.launcher.spin(3000 * much);
            if (which == 2) return r.lift.to(25 * much);
            if (which == 3) return kind == 0 ? r.turret.to(200 * much - 100) : r.turret.follow(() -> 100 * Math.sin(r.pose().y / 20));
            if (which == 4) return r.claw.to(kind == 0 ? "open" : "closed");
            Path path = Path.from(START).lineTo(-40 + 30 * much, -40).lineTo(-20, 20 * much - 10).build();
            return kind == 0 ? r.drive.follow(path) : kind == 1 ? r.drive.goTo(-30, 30 * much, 90 * much) : r.drive.turnTo(360 * much);
        }
    }

    /** What a state machine does if it doesn't care whether it has asked already. */
    @Test
    public void aStateMachineGoesOn() {
        Path there = Path.from(START).lineTo(-10, -40).lineTo(-10, 0).build(), back = Path.after(there).lineTo(-10, -40).lineTo(-60, -40).build();
        Program p = new Program();
        int[] state = {0};
        p.loops(9, () -> {
            Robot r = p.robot;
            if (state[0] == 0) r.run(r.drive.follow(there));
            else if (state[0] == 1) r.run(r.lift.to(12));
            else if (state[0] == 2) r.run(r.drive.follow(back));
            if (state[0] == 1 ? r.lift.atGoal() && r.lift.goal() == 12 : state[0] < 3 && !r.drive.isBusy()) state[0]++;
        });
        assertEquals(3, state[0]);
        assertTrue("" + p.hardware.truePose(), p.hardware.truePose().distanceTo(START) < 0.5);
    }

    /** It is asked for again after a break. So it is a new wish. */
    @Test
    public void beginsAgainAfterABreak() {
        Program p = new Program();
        Path path = Path.from(START).lineTo(-30, -40).build();
        for (int i = 0; i < 2; i++) {
            p.loops(2, () -> p.robot.run(p.robot.drive.follow(path)));
            assertEquals(-30, p.hardware.truePose().x, 0.5);
            assertFalse(p.robot.drive.isBusy());
            p.robot.run(p.robot.drive.goTo(-50, -20, 0));
            assertTrue(p.robot.drive.isBusy());
            p.loops(2, () -> {});
            assertEquals(-50, p.hardware.truePose().x, 0.5);
        }
    }

    /** Such as a turret that has to point at something while the robot drives. */
    @Test
    public void aGoalThatMovesALittleInEveryLoop() {
        Program p = new Program();
        p.loops(3, () -> {
            p.robot.run(p.robot.turret.to(20 * p.now));
            p.robot.run(p.robot.lift.to(4 * p.now));
        });
        assertEquals(60, p.hardware.simMotor("turret").truePosition() / 8, 3);
        assertEquals(12, p.hardware.simMotor("lift").truePosition() / 100, 0.5);

        p.hardware.simMotor("lift").highestTicks = 1300;
        p.loops(5, () -> p.robot.run(p.robot.lift.to(4 * p.now)));
        assertTrue(p.robot.lift.isBlocked());
        double amps = Math.abs(p.hardware.simMotor("lift").amps());
        assertTrue(amps + " A", amps < 4); // it no longer pushes with all of its power
    }

    /** Loops can be slow, for example because of a color sensor. */
    @Test
    public void slowLoops() {
        Program p = new Program();
        Path path = Path.from(START).lineTo(-10, -40).lineTo(-10, 0).lineTo(-50, 0).build();
        for (int i = 0; i < 60; i++) {
            p.robot.run(p.robot.drive.follow(path));
            p.robot.loop();
            for (int k = 0; k < 13; k++) { // the second thread goes on meanwhile
                p.hardware.advance(0.01);
                p.robot.goOnAlone(true);
            }
        }
        assertTrue("" + p.hardware.truePose(), p.hardware.truePose().distanceTo(path.end()) < 0.5);
        assertFalse(p.robot.drive.isBusy());
    }

    /** With a time limit, an intake runs for as long as somebody asks for it, and for so much longer. */
    @Test
    public void aTimeLimitCountsFromTheLastTime() {
        Program p = new Program();
        int[] off = {0};
        p.loops(1, () -> {
            p.robot.run(p.robot.intake.in().timeout(0.2));
            if (p.now > 0.05 && p.robot.intake.status().equals("off")) off[0]++;
        });
        assertEquals(0, off[0]);
        p.loops(0.15, () -> {});
        assertEquals("in", p.robot.intake.status());
        p.loops(0.1, () -> {});
        assertEquals("off", p.robot.intake.status());
        // The same until it has a ball. Then it stays off, although somebody still asks for it.
        boolean[] ball = {false};
        p.loops(1, () -> p.robot.run(p.robot.intake.in().with(p.robot.claw.to("open")).timeout(0.2).until(() -> ball[0])));
        assertEquals("in", p.robot.intake.status());
        ball[0] = true;
        p.loops(0.02, () -> p.robot.run(p.robot.intake.in().with(p.robot.claw.to("open")).timeout(0.2).until(() -> ball[0])));
        p.loops(1, () -> {
            assertEquals("off", p.robot.intake.status());
            p.robot.run(p.robot.intake.in().with(p.robot.claw.to("open")).timeout(0.2).until(() -> ball[0]));
        });
    }

    /** A driver who moves a stick has the robot, even while a button is still held that asks for something else in every loop. */
    @Test
    public void theDriverTakesOver() {
        Program p = new Program();
        Robot r = p.robot;
        Gamepad gamepad = new Gamepad();
        Runnable button = () -> r.run(r.drive.goTo(20, -40, 0));
        p.loops(0.6, () -> {
            r.driveWith(gamepad); // some do this in every loop, too
            button.run();
        });
        assertTrue(r.drive.isBusy());
        gamepad.left_stick_y = -1;
        p.loops(0.6, button);
        assertFalse(r.drive.isBusy());
        gamepad.left_stick_y = 0;
        p.loops(1, button);
        Pose there = p.hardware.truePose();
        assertTrue("" + there, there.x < 0 && there.y > -30);
        p.loops(1, button);
        assertTrue(p.hardware.truePose().distanceTo(there) < 0.5);
        p.loops(0.2, () -> {}); // let go, and once more
        p.loops(2.5, button);
        assertTrue("" + p.hardware.truePose(), p.hardware.truePose().distanceTo(Pose.of(20, -40, 0)) < 0.5);
        gamepad.left_stick_y = -1;
        p.loops(0.5, button); // it is there already, so the driver only drives away
        assertTrue("" + p.hardware.truePose(), p.hardware.truePose().y > -30);
    }

    /** One command takes over from another one that does the same. Whoever has asked last can end it. */
    @Test
    public void twoButtonsForTheSameThing() {
        Program p = new Program();
        boolean[] pressed = new boolean[2];
        for (int i = 0; i < 2; i++) {
            int button = i;
            p.robot.scheduler().when(() -> pressed[button]).whileHeld(p.robot.intake.in());
        }
        pressed[0] = true;
        p.loops(0.1, () -> {});
        assertEquals("in", p.robot.intake.status());
        pressed[1] = true;
        p.loops(0.1, () -> {});
        pressed[0] = false;
        p.loops(0.1, () -> assertEquals("in", p.robot.intake.status()));
        pressed[1] = false;
        p.loops(0.1, () -> {});
        assertEquals("off", p.robot.intake.status());
    }

    /** A sensor that flickers presses its button again right after the command is done. */
    @Test
    public void eachPressOfAButtonStartsItsCommand() {
        Program p = new Program();
        boolean[] pressed = {false};
        int[] did = {0};
        p.robot.scheduler().when(() -> pressed[0]).onPress(sequence(run(() -> did[0]++)));
        p.loops(0.2, () -> pressed[0] ^= true);
        assertEquals(10, did[0]);
    }

    @Test
    public void somethingElseInBetween() {
        Program p = new Program();
        Robot r = p.robot;
        p.loops(2, () -> r.run(r.lift.to(15)));
        assertEquals(15, r.lift.position(), 0.6);
        r.lift.aim(5);
        p.loops(1.5, () -> {});
        assertEquals(5, r.lift.position(), 0.6);
        p.loops(1.5, () -> r.run(r.lift.to(15)));
        r.lift.aim(5); // without a command, and while somebody asks for the other place
        p.loops(1.5, () -> r.run(r.lift.to(15)));
        assertEquals(15, r.lift.position(), 0.6);
        p.loops(0.5, () -> r.run(r.claw.to("closed")));
        r.claw.set("open");
        p.loops(0.5, () -> r.run(r.claw.to("closed")));
        assertEquals("closed", r.claw.position());
    }

    /** What a mechanism does when it has nothing else to do goes on for as long as nobody needs it. */
    @Test
    public void whatItDoesWhenIdleBeginsAgain() {
        Program p = new Program();
        int[] blinks = {0};
        p.robot.scheduler().whenIdle("lights", sequence(run(() -> blinks[0]++), waitSeconds(0.095)));
        p.loops(1, () -> {});
        assertEquals(10, blinks[0], 1);
    }

    /** Before START somebody may ask over and over as well. The last one counts. */
    @Test
    public void beforeStart() {
        Program p = new Program();
        Robot r = p.robot;
        r.scheduler().holdBack(r.drive);
        List<Command> all = new ArrayList<>();
        p.loops(1, () -> {
            all.add(r.drive.goTo(-40 + all.size() % 2, -40, 0));
            r.run(all.get(all.size() - 1));
        });
        assertEquals(START.x, p.hardware.truePose().x, 0.1);
        assertFalse(all.get(3).isRunning());
        r.scheduler().holdBack(null);
        p.loops(0.05, () -> {});
        assertEquals(1, r.scheduler().running().size());
        assertTrue(all.get(all.size() - 1).isRunning());
        p.loops(2, () -> {});
        assertEquals(-39, p.hardware.truePose().x, 0.3);
    }

    /** Nobody can tell whether two pieces of a team's own code do the same. So such a sequence begins anew each time, and somebody should know. */
    @Test
    public void aSequenceWithOwnCode() {
        Program p = new Program();
        Robot r = p.robot;
        int[] kicks = {0};
        p.loops(0.3, () -> r.run(sequence(r.claw.to("open"), run(() -> kicks[0]++)).named("launch")));
        assertEquals("[]", r.problems().toString()); // a short push of a button is all right
        p.loops(1, () -> {});
        assertEquals(1, kicks[0]);
        p.loops(1, () -> r.run(sequence(r.claw.to("open"), run(() -> kicks[0]++)).named("launch")));
        assertEquals(1, kicks[0]);
        assertEquals("[\"launch: step 1 of 2: claw open\" is started again in every loop, so it never gets any further. Start a sequence only once,"
                + " for example with gamepad1.aWasPressed(), or when your program goes on to its next state.]", r.problems().toString());
    }
}
