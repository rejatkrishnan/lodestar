package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.Gamepad;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.ftc.LodestarAuto;
import io.github.rejatkrishnan.lodestar.ftc.LodestarTeleOp;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.path.PathBuilder;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.tuning.AutoTuner;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Random;
import org.junit.Test;

/**
 * Robots that nobody thought of, in programs that nobody thought of. Each robot has another weight, other motors and wheels, its odometry
 * wheels in other places, and loops that are quicker or slower. Auto Tune finds out about it, and then it has to drive.
 */
public class AnyRobotTest {
    private static final int ROBOTS = 24;
    private static final AnyRobot[] ROBOT = new AnyRobot[ROBOTS];

    private static synchronized AnyRobot robot(int number) {
        if (ROBOT[number] == null) ROBOT[number] = new AnyRobot(number);
        return ROBOT[number];
    }

    private static double between(Random r, double low, double high) {
        return low + (high - low) * r.nextDouble();
    }

    /** Every second robot has a twisted frame, and the last two of every four are tall. */
    private static final class AnyRobot {
        final int number;
        final boolean threeWheels;
        /** Seconds that a loop takes. */
        final double loop;
        private final RobotCalibration tuned;

        AnyRobot(int number) {
            this.number = number;
            threeWheels = number % 3 == 0;
            loop = between(new Random(number), 0.007, 0.03);
            SimHardware hardware = new SimHardware(body(1), number);
            build(hardware);
            TestRobot robot = new TestRobot(threeWheels, false);
            robot.connect(hardware);
            AutoTuner tuner = new AutoTuner(robot);
            while (!tuner.step()) hardware.advance(loop);
            assertTrue("robot " + number + ": " + tuner.problem(), tuner.result() != null);
            tuned = tuner.result();
        }

        private SimConfig body(double floor) {
            Random r = new Random(500 + number);
            SimConfig c = new SimConfig();
            c.mass = between(r, 7, 19);
            c.inertia = c.mass * between(r, 0.023, 0.042);
            c.halfWheelbase = between(r, 0.13, 0.19);
            c.halfTrack = between(r, 0.13, 0.19);
            c.comForward = between(r, -0.04, 0.04);
            c.comLeft = between(r, -0.03, 0.03);
            double slower = 312.0 / new int[] {223, 312, 435, 537}[r.nextInt(4)];
            c.freeSpeed /= slower;
            c.stallTorque *= slower;
            c.gearFriction = between(r, 0.07, 0.25) * slower;
            c.wheelInertia = 0.0005 + 0.0026 * slower * slower;
            c.grip = floor * between(r, 0.6, 1);
            c.rollerDrag = between(r, 0.026, 0.09);
            c.twistDrag = between(r, 0, 0.9) * c.mass / 13.6;
            c.batteryVolts = between(r, 12.1, 13.8);
            c.commandDelay = between(r, 0.004, 0.03);
            if (number % 2 == 1) c.twistedFrame = between(r, -0.3, 0.3);
            if (number % 4 >= 2) {
                c.comHeight = between(r, 0.14, 0.24);
                c.rockShare = between(r, 1, 1.5);
            }
            return c;
        }

        private void build(SimHardware hardware) {
            Random r = new Random(900 + number);
            for (int i = 0; i < 4; i++) hardware.motorsBackward[i] = r.nextBoolean();
            hardware.pods.forwardReversed = r.nextBoolean();
            hardware.pods.forwardRightReversed = r.nextBoolean();
            hardware.pods.strafeReversed = r.nextBoolean();
            hardware.pods.forwardLeft = between(r, threeWheels ? 3 : -7, 7);
            hardware.pods.forwardRightLeft = between(r, -7, -3);
            hardware.pods.strafeForward = between(r, -7, 7);
        }

        /** This robot on a floor with such a share of the usual grip. */
        SimHardware on(double floor, long day) {
            SimHardware hardware = new SimHardware(body(floor), day);
            build(hardware);
            hardware.saveCalibration(tuned);
            return hardware;
        }
    }

    // ---- Turns and drives to a place -----------------------------------------------------------

    /** Lets every robot turn to 4 headings, or drive to 4 places. Returns how far it went too far each time, the smallest first. */
    private double[] tooFar(boolean drives, double floor, double loop) {
        double[] all = new double[4 * ROBOTS];
        for (int i = 0; i < ROBOTS; i++) {
            SimHardware hardware = robot(i).on(floor, 100 + i);
            TestRobot robot = new TestRobot(robot(i).threeWheels, false);
            robot.connect(hardware);
            hardware.place(Pose.ZERO);
            robot.drive.setPose(Pose.ZERO);
            Random r = new Random(i);
            for (int k = 0; k < 4; k++) {
                Pose from = robot.pose();
                double turn = Math.toRadians(between(r, 20, 170)) * (r.nextBoolean() ? 1 : -1);
                double far = drives ? between(r, 25, 60) : 0, way = between(r, 0, 2 * Math.PI);
                // Always toward the middle of the field.
                if (from.x * Math.cos(way) + from.y * Math.sin(way) > 0) way += Math.PI;
                Pose to = new Pose(from.x + far * Math.cos(way), from.y + far * Math.sin(way), from.heading + turn);
                Command move = drives ? robot.drive.goTo(to) : robot.drive.turnTo(to.headingDegrees());
                robot.run(move);
                double most = 0, end = Double.NaN, began = hardware.sim.seconds();
                while (Double.isNaN(end) || hardware.sim.seconds() < end + 0.4) {
                    robot.loop();
                    hardware.advance(loop);
                    Pose at = robot.pose();
                    double turned = Math.toDegrees(Angles.wrap(at.heading - to.heading)) * Math.signum(turn);
                    double gone = (at.x - to.x) * Math.cos(way) + (at.y - to.y) * Math.sin(way);
                    if (drives) most = Math.max(most, gone);
                    else if (Math.abs(turned) < 90 && hardware.sim.seconds() > began + 0.1) most = Math.max(most, turned);
                    if (Double.isNaN(end) && !robot.scheduler().isRunning(move)) {
                        end = hardware.sim.seconds();
                        String what = "robot " + i + ", floor " + floor + ", loops of " + loop + " s, " + from + " to " + to + ": ";
                        assertFalse(what + "gave up", robot.drive.follower().gaveUp());
                        assertTrue(what + "ended at " + at, at.distanceTo(to) < 0.8 && Math.abs(turned) < 2.5);
                    }
                }
                all[4 * i + k] = most;
            }
        }
        Arrays.sort(all);
        return all;
    }

    @Test
    public void turnsToAHeadingAndNotFurther() {
        for (double floor : new double[] {1, 0.7}) {
            for (double loop : new double[] {0.008, 0.02, 0.035}) {
                double[] degrees = tooFar(false, floor, loop);
                String when = "on floor " + floor + " with loops of " + loop + " s: ";
                double most = floor == 1 ? 4 : 8, usual = loop < 0.03 ? 0.6 : 2.5;
                assertTrue(when + degrees[degrees.length - 1], degrees[degrees.length - 1] < most);
                assertTrue(when + degrees[degrees.length * 9 / 10], degrees[degrees.length * 9 / 10] < usual);
            }
        }
    }

    @Test
    public void drivesToAPlaceAndNotFurther() {
        for (double floor : new double[] {1, 0.7}) {
            for (double loop : new double[] {0.008, 0.02, 0.035}) {
                double[] inches = tooFar(true, floor, loop);
                String when = "on floor " + floor + " with loops of " + loop + " s: ";
                assertTrue(when + inches[inches.length - 1], inches[inches.length - 1] < 0.4);
            }
        }
    }

    // ---- Simulated robots that are made from a tuning ------------------------------------------

    /** A team can try its programs on one that drives like its own robot. */
    @Test
    public void aRobotThatIsMadeFromTheTuningTakesAsLong() {
        double sum = 0;
        for (int i = 0; i < ROBOTS; i++) {
            AnyRobot any = robot(i);
            Path path = AnyPathTest.somewhere(new Random(i), Path.from(-20, -20, 45 * (i % 8)), -20, -20).build();
            double real = TestRobot.secondsFor(path, new TestRobot(any.threeWheels, false), any.on(1, 300 + i));
            double like = TestRobot.secondsFor(path, new TestRobot(any.threeWheels, false), SimHardware.like(any.tuned, 400 + i));
            assertEquals("robot " + i + " needs " + real + " s", 1, like / real, 0.06);
            sum += like / real;
        }
        assertEquals("on average", 1, sum / ROBOTS, 0.015);
    }

    // ---- Whole programs ------------------------------------------------------------------------

    /** 4 to 10 drives, turns and waits, one after the other. Some of them are cut short. */
    private static final class AnyProgram extends LodestarAuto {
        final List<String> wrong = new ArrayList<>();
        final Pose start;
        private final Random r;

        AnyProgram(TestRobot robot, Random r) {
            use(robot);
            this.r = r;
            start = Pose.of(between(r, -50, 50), between(r, -50, 50), 45 * r.nextInt(8));
        }

        @Override
        protected Pose startPose() {
            return start;
        }

        @Override
        protected Command plan() {
            Drive drive = robot().drive;
            List<Command> all = new ArrayList<>();
            Pose at = start; // where the robot should be so far
            Path before = null; // a path that drives on into the next one
            for (int left = 4 + r.nextInt(7); left > 0; left--) {
                double kind = before == null ? r.nextDouble() : 0;
                if (kind < 0.55) {
                    // Now and then a path begins a little beside the place where the robot is.
                    Pose from = r.nextInt(6) > 0 ? at : new Pose(at.x + between(r, -4, 4), at.y + between(r, -4, 4), at.heading);
                    PathBuilder builder = before == null ? Path.from(from) : Path.after(before);
                    if (r.nextInt(3) > 0) AnyPathTest.somewhere(r, builder, at.x, at.y);
                    else builder.lineTo(at.x + between(r, -4, 4), at.y + between(r, -4, 4)).turnTo(45 * r.nextInt(8));
                    if (r.nextInt(10) == 0) builder.gentle(between(r, 0.3, 1));
                    if (r.nextInt(10) == 0) builder.maxSpeed(between(r, 5, 40));
                    if (r.nextInt(8) == 0) builder.dontStop();
                    Path path = builder.build();
                    before = path.stopsAtEnd() ? null : path;
                    at = path.end();
                    add(all, "" + path, drive.follow(path), before == null ? at : null, before == null ? at : null);
                } else if (kind < 0.75) {
                    at = Pose.of(between(r, -52, 52), between(r, -52, 52), 45 * r.nextInt(8));
                    add(all, "goTo " + at, drive.goTo(at), at, at);
                } else if (kind < 0.85) {
                    at = at.withHeadingDegrees(45 * r.nextInt(8));
                    add(all, "turnTo " + at.headingDegrees(), drive.turnTo(at.headingDegrees()), null, at);
                } else if (kind < 0.9) {
                    Vec2 point = Vec2.of(between(r, -70, 70), between(r, -70, 70));
                    at = new Pose(at.x, at.y, at.angleTo(point));
                    add(all, "face " + point, drive.face(point), null, null);
                } else {
                    all.add(r.nextBoolean() ? waitSeconds(between(r, 0, 1.5)) : drive.holdPosition().timeout(between(r, 0.1, 1.5)));
                }
            }
            return sequence(all.toArray(new Command[0]));
        }

        /** Adds a step. Nothing but a path that drives on may leave the robot anywhere else than at its goal. */
        private void add(List<Command> all, String what, Command command, Pose goal, Pose heading) {
            if (goal != null || heading != null) {
                // One in eight steps ends too early.
                if (r.nextInt(16) == 0) {
                    all.add(command.timeout(between(r, 0.1, 1.5)));
                    return;
                }
                if (r.nextInt(16) == 0) {
                    double inches = between(r, 0, 40);
                    all.add(command.until(() -> robot().drive.follower().distanceAlongPath() > inches));
                    return;
                }
            }
            all.add(command);
            all.add(run(() -> {
                Pose at = robot().pose();
                boolean there = goal == null || at.distanceTo(goal) < 0.9;
                boolean turned = goal == null && heading == null || Math.abs(at.headingErrorDegrees(heading)) < 3;
                if (robot().drive.follower().gaveUp()) wrong.add(what + ": gave up at " + at);
                else if (!there || !turned) wrong.add(what + ": ended at " + at);
            }));
        }
    }

    @Test
    public void drivesAnyProgram() {
        List<String> wrong = new ArrayList<>();
        for (int i = 0; i < 14 * ROBOTS; i++) {
            AnyRobot any = robot(i % ROBOTS);
            Random r = new Random(1000 + i);
            SimHardware hardware = any.on(r.nextInt(3) == 0 ? between(r, 0.6, 1) : 1, i);
            TestRobot robot = new TestRobot(any.threeWheels, false);
            AnyProgram program = new AnyProgram(robot, r);
            hardware.place(program.start);
            robot.connect(hardware);
            program.prepare();
            while (!program.tickBeforeStart()) hardware.advance(any.loop);
            program.startPressed();
            double began = hardware.sim.seconds();
            while (!program.isFinished() && hardware.sim.seconds() < began + 120) {
                program.tick();
                hardware.advance(any.loop);
            }
            if (!program.isFinished()) program.wrong.add("not finished");
            for (String what : program.wrong) wrong.add("program " + i + ", robot " + any.number + ": " + what);
            robot.close();
            TestRobot.restartApp();
        }
        assertTrue(wrong.toString(), wrong.isEmpty());
    }

    // ---- Driver control ------------------------------------------------------------------------

    /** Somebody who does something else with the sticks and the buttons again and again. */
    private static final class AnyDriver extends LodestarTeleOp {
        private static final Vec2 HIVE = new Vec2(0, -12.75);
        final List<String> wrong = new ArrayList<>();
        /** In degrees: how far beside the stick the robot goes, the same while it turns, and how far beside the HIVE it looks. */
        final List<Double> beside = new ArrayList<>(), whileItTurns = new ArrayList<>(), offTheAim = new ArrayList<>();
        private final Gamepad pad = new Gamepad();
        private SimHardware hardware;
        private double loop;
        private Random r;
        private Pose goal = Pose.ZERO;
        private Command go;

        @Override
        protected void bindings() {
            Drive drive = robot().drive;
            driveWith(pad); // the driver looks along y
            go = drive.goTo(() -> goal);
            when(() -> pad.x).onPress(go);
            when(() -> pad.y).whileHeld(drive.sticks(() -> -pad.left_stick_y, () -> -pad.left_stick_x, () -> 0).aimAt(HIVE));
        }

        void drives(AnyRobot any, SimHardware on, Random r, int moves) {
            hardware = on;
            loop = any.loop;
            this.r = r;
            TestRobot robot = new TestRobot(any.threeWheels, false);
            use(robot);
            gamepad1 = pad;
            hardware.place(Pose.ZERO);
            robot.connect(hardware);
            prepare();
            while (!tickBeforeStart()) hardware.advance(loop);
            robot.drive.setPose(Pose.ZERO);
            startPressed();
            for (int i = 0; i < moves; i++) {
                double kind = r.nextDouble();
                if (kind < 0.2) goesToAPlace();
                else if (kind < 0.4) letsGo();
                else pushesTheStick();
            }
            robot.close();
            TestRobot.restartApp();
        }

        private void go(double seconds) {
            for (double end = hardware.sim.seconds() + seconds; hardware.sim.seconds() < end; ) {
                tick();
                hardware.advance(loop);
            }
        }

        private void stick(double far, double way, double turn, boolean aims) {
            pad.left_stick_x = (float) (far * Math.cos(way));
            pad.left_stick_y = (float) (-far * Math.sin(way));
            pad.right_stick_x = (float) turn;
            pad.y = aims;
        }

        /** One in three times the driver has something else in mind before the robot is there. */
        private void goesToAPlace() {
            stick(0, 0, 0, false);
            goal = Pose.of(between(r, -50, 50), between(r, -50, 50), 45 * r.nextInt(8));
            pad.x = true;
            go(0.05);
            pad.x = false;
            double most = r.nextInt(3) == 0 ? 0.5 : 5;
            for (double t = 0; t < most && robot().scheduler().isRunning(go); t += 0.05) go(0.05);
            Pose at = robot().pose();
            boolean there = at.distanceTo(goal) < 0.9 && Math.abs(at.headingErrorDegrees(goal)) < 3;
            if (robot().scheduler().isRunning(go) ? most == 5 : !there) wrong.add("goTo " + goal + ": it is at " + at);
        }

        private void letsGo() {
            stick(0, 0, 0, false);
            double seconds = between(r, 0.2, 2);
            go(seconds);
            if (seconds < 1 || robot().scheduler().isRunning(go)) return;
            Twist v = hardware.sim.trueVelocity();
            if (v.speed() > 0.5 || Math.abs(v.omega) > 0.05) wrong.add("the driver let go " + seconds + " s ago, but it moves at " + v);
        }

        private void pushesTheStick() {
            Pose from = hardware.sim.truePose();
            double way = between(r, 0, 2 * Math.PI), seconds = between(r, 0.2, 2);
            // Always toward the middle of the field.
            if (from.x * Math.cos(way) + from.y * Math.sin(way) > 0) way += Math.PI;
            boolean aims = r.nextInt(3) == 0, turns = !aims && r.nextInt(3) == 0;
            stick(between(r, 0.4, 1), way, turns ? between(r, -1, 1) : 0, aims);
            go(seconds);
            if (seconds < 1) return;
            Pose at = hardware.sim.truePose();
            Twist v = hardware.sim.trueVelocity().rotate(at.heading);
            double off = Math.abs(Math.toDegrees(Angles.wrap(Math.atan2(v.vy, v.vx) - way)));
            (turns ? whileItTurns : beside).add(off);
            // It takes a while to look the other way around while driving, and close to the HIVE it has to turn fast.
            boolean close = Math.min(from.distanceTo(HIVE), at.distanceTo(HIVE)) < 25;
            if (!aims || close || Math.abs(Angles.wrap(from.heading - from.angleTo(HIVE))) > Math.PI / 2) return;
            offTheAim.add(Math.abs(Math.toDegrees(Angles.wrap(robot().pose().heading - robot().pose().angleTo(HIVE)))));
        }
    }

    private static void check(String what, List<Double> degrees, double average, double most) {
        double sum = 0, worst = 0;
        for (double each : degrees) {
            sum += each;
            worst = Math.max(worst, each);
        }
        String all = what + ": " + sum / degrees.size() + " degrees on average, " + worst + " at most, in " + degrees.size() + " moves";
        assertTrue(all, degrees.size() > 30 && sum / degrees.size() < average && worst < most);
    }

    @Test
    public void anybodyCanDriveIt() {
        List<String> wrong = new ArrayList<>();
        List<Double> beside = new ArrayList<>(), whileItTurns = new ArrayList<>(), offTheAim = new ArrayList<>();
        for (int i = 0; i < 2 * ROBOTS; i++) {
            AnyDriver driver = new AnyDriver();
            driver.drives(robot(i % ROBOTS), robot(i % ROBOTS).on(i < ROBOTS ? 1 : 0.7, i), new Random(2000 + i), 30);
            for (String what : driver.wrong) wrong.add("driver " + i + ": " + what);
            beside.addAll(driver.beside);
            whileItTurns.addAll(driver.whileItTurns);
            offTheAim.addAll(driver.offTheAim);
        }
        assertTrue(wrong.toString(), wrong.isEmpty());
        check("beside the stick", beside, 1.5, 10);
        check("beside the stick while it turns", whileItTurns, 3, 14);
        check("beside the HIVE", offTheAim, 0.3, 2);
    }
}
