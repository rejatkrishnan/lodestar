package io.github.rejatkrishnan.lodestar;

import static io.github.rejatkrishnan.lodestar.command.Commands.sequence;
import static io.github.rejatkrishnan.lodestar.command.Commands.together;
import static io.github.rejatkrishnan.lodestar.command.Commands.waitSeconds;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.hardware.Devices;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.Odometry;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.Mechanism;
import io.github.rejatkrishnan.lodestar.mechanism.PositionMotor;
import io.github.rejatkrishnan.lodestar.mechanism.Roller;
import io.github.rejatkrishnan.lodestar.mechanism.Sensor;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.function.Consumer;
import org.junit.Test;

/**
 * A division of zero by zero in a team's own code gives NaN, which stands for "not a number", and so does everything that is worked out from it.
 * If the robot ever took that for the place of a lift, it would never know again where the lift is. So this has to do nothing at all.
 */
public class NotANumberTest {
    private static final Pose START = Pose.of(-60, -40, 0), GOAL = Pose.of(-20, -20, 90);

    private static class Robot extends LodestarRobot {
        final PositionMotor lift = add(PositionMotor.lift("lift").ticksPerUnit(100).limits(0, 30));
        final Flywheel launcher = add(new Flywheel("launcher").shot(30, 2000).shot(60, 3000));
        final Roller intake = add(new Roller("intake"));
        final Sensor bottom = add(new Sensor("bottom"));
        final Own own = add(new Own());

        Robot() {
            motors("fl", "fr", "bl", "br");
            pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            size(17, 16);
            hideDashboard();
        }
    }

    /** A mechanism of the team's own. */
    private static final class Own extends Mechanism {
        double pulls;

        Own() {
            super("own");
        }

        @Override
        protected void connect(Devices devices) {}

        @Override
        public double load() {
            return pulls;
        }
    }

    /** A sensor of the team's own that finds out its speed by dividing. */
    private static final class OwnOdometry extends Robot {
        Pose says; // instead of what is right
        Twist speed;

        OwnOdometry(SimHardware hardware) {
            odometry("own", (h, c) -> new Odometry() {
                private Pose was = hardware.truePose(), is = was;
                private double wasAt, isAt = hardware.clock().seconds();

                @Override
                public void update() {
                    was = is;
                    wasAt = isAt;
                    is = hardware.truePose();
                    isAt = hardware.clock().seconds();
                }

                @Override
                public Pose pose() {
                    return says != null ? says : is;
                }

                @Override
                public Twist velocity() {
                    double seconds = isAt - wasAt;
                    return speed != null ? speed : new Twist((is.x - was.x) / seconds, (is.y - was.y) / seconds, Angles.wrap(is.heading
                            - was.heading) / seconds).rotate(-is.heading);
                }
            });
        }
    }

    private final SimHardware hardware = new SimHardware(new SimConfig(), 8);
    private Robot robot = new Robot();

    private void starts() {
        starts(START);
    }

    private void starts(Pose said) {
        TestRobot.restartApp();
        hardware.saveCalibration(TestRobot.tunedOnce());
        hardware.place(START);
        robot.connect(hardware);
        hardware.matchMechanisms(robot);
        robot.drive.setPose(said);
        while (!robot.loopBeforeStart(true)) hardware.advance(0.01);
        robot.started(true);
        loops(0.3);
    }

    private void loops(double seconds) {
        for (double t = 0; t < seconds; t += 0.01) {
            robot.loop();
            hardware.advance(0.01);
        }
    }

    /** For a moment, the team's code says this. After that, everything has to work as always. */
    private static void ignores(String what, Consumer<NotANumberTest> code) {
        ignores(what, new NotANumberTest(), code);
    }

    private static void ignores(String what, NotANumberTest it, Consumer<NotANumberTest> code) {
        it.starts();
        Robot robot = it.robot;
        robot.run(together(robot.lift.to(6), robot.launcher.spin(1500)));
        it.loops(0.4);
        code.accept(it);
        it.loops(0.3);
        robot.own.pulls = 0;
        Pose before = it.hardware.truePose();
        assertTrue(what + ": the robot thinks that it is at " + robot.pose() + " instead of " + before, robot.pose().distanceTo(before) < 1);
        robot.run(robot.drive.goTo(GOAL));
        robot.run(robot.lift.to(12));
        robot.run(robot.launcher.spin(3000));
        robot.run(robot.intake.spin(0.5));
        it.loops(4);
        Pose is = it.hardware.truePose();
        assertTrue(what + ": the robot is at " + is, is.distanceTo(GOAL) < 1);
        assertEquals(what + ": lift", 12, it.hardware.simMotor("lift").truePosition() / 100, 0.6);
        assertTrue(what + ": " + robot.launcher.status(), robot.launcher.ready());
        assertTrue(what + ": intake", Math.abs(it.hardware.simMotor("intake").trueSpeed()) > 100);
    }

    @Test
    public void lifts() {
        ignores("to", it -> it.robot.run(it.robot.lift.to(Double.NaN)));
        ignores("follow", it -> it.robot.run(it.robot.lift.follow(() -> Double.NaN)));
        ignores("aim", it -> it.robot.lift.aim(Double.NaN));
        ignores("manual", it -> it.robot.run(it.robot.lift.manual(() -> Double.NaN)));
        ignores("home", it -> it.robot.run(it.robot.lift.homeAgainstStop(Double.NaN, 6).timeout(0.1)));
        ignores("home at", it -> it.robot.run(it.robot.lift.homeAgainstStop(0, Double.NaN)));
        ignores("home at a sensor", it -> it.robot.run(it.robot.lift.homeAt(it.robot.bottom, Double.NaN, 6).timeout(0.1)));
        ignores("where that is", it -> it.robot.run(it.robot.lift.homeAt(it.robot.bottom, 0, Double.NaN)));
    }

    /** Somebody may well mean this. */
    @Test
    public void goesAsHighAsItCan() {
        starts();
        robot.run(robot.lift.to(Double.POSITIVE_INFINITY));
        loops(3);
        assertEquals(30, robot.lift.position(), 0.6);
        assertTrue(robot.problems().toString(), robot.problems().isEmpty());
    }

    @Test
    public void launchers() {
        ignores("set", it -> it.robot.launcher.set(Double.NaN));
        ignores("spin", it -> it.robot.run(it.robot.launcher.spin(Double.NaN)));
        ignores("spinUp", it -> it.robot.run(it.robot.launcher.spinUp(Double.NaN)));
        ignores("trackDistance", it -> it.robot.run(it.robot.launcher.trackDistance(() -> Double.NaN)));
        ignores("next to nothing", it -> it.robot.launcher.set(Double.MIN_VALUE));
        ignores("absurd", it -> it.robot.launcher.set(1e200));
    }

    /** The same when it stands still, so that nobody doubts that. */
    @Test
    public void launcherThatStands() {
        starts();
        robot.launcher.set(Double.MIN_VALUE);
        loops(0.5);
        robot.run(robot.launcher.spin(3000));
        loops(3);
        assertTrue(robot.launcher.status(), robot.launcher.ready());
    }

    @Test
    public void rollersAndOwnMechanisms() {
        ignores("set", it -> it.robot.intake.set(Double.NaN));
        ignores("spin", it -> it.robot.run(it.robot.intake.spin(Double.NaN)));
        ignores("load", it -> it.robot.own.pulls = Double.NaN);
        ignores("endless load", it -> it.robot.own.pulls = Double.POSITIVE_INFINITY);
    }

    @Test
    public void places() {
        ignores("goTo", it -> it.robot.run(it.robot.drive.goTo(Double.NaN, 0, 90)));
        ignores("goTo with a heading", it -> it.robot.run(it.robot.drive.goTo(() -> new Pose(0, 0, Double.NaN))));
        ignores("goTo nowhere", it -> it.robot.run(it.robot.drive.goTo(() -> null)));
        ignores("findWayTo", it -> it.robot.run(it.robot.drive.findWayTo(0, Double.NaN, 90)));
        ignores("findWayTo with a heading", it -> it.robot.run(it.robot.drive.findWayTo(() -> new Pose(0, -45, Double.NaN))));
        ignores("findWayTo nowhere", it -> it.robot.run(it.robot.drive.findWayTo(() -> null)));
        ignores("turnTo", it -> it.robot.run(it.robot.drive.turnTo(Double.NaN)));
        ignores("face", it -> it.robot.run(it.robot.drive.face(new Vec2(Double.NaN, 0))));
        ignores("setPose", it -> it.robot.drive.setPose(new Pose(Double.NaN, 0, 0)));
        ignores("setHeading", it -> it.robot.drive.setHeading(Double.NaN));
        ignores("limitSpeed", it -> it.robot.drive.limitSpeed(Double.NaN));
    }

    /** A camera that sees no ball may say anything about where it lies. The robot still finds its way, and names the mistake. */
    @Test
    public void things() {
        NotANumberTest it = new NotANumberTest();
        it.starts();
        it.robot.drive.avoid(Obstacle.circle("ball", Double.NaN, 0, 3), Obstacle.circle("other ball", 0, 0, Double.POSITIVE_INFINITY));
        it.robot.run(it.robot.drive.findWayTo(GOAL));
        it.loops(4);
        assertTrue("it is at " + it.hardware.truePose(), it.hardware.truePose().distanceTo(GOAL) < 1);
        assertEquals("[" + Lodestar.notANumber("The place of ball in avoid(...)", Double.NaN) + "]", it.robot.problems().toString());
    }

    /** Nobody knows where the robot is then. It must not take the middle of the field for its place, and drive off. */
    @Test
    public void startsNowhere() {
        for (Pose said : new Pose[] {new Pose(Double.NaN, 0, 0), null}) {
            NotANumberTest it = new NotANumberTest();
            it.starts(said);
            Robot robot = it.robot;
            assertTrue(robot.drive.isLost());
            assertTrue(robot.problems().toString(), robot.problems().toString().contains("setPose(...)"));
            robot.run(robot.drive.goTo(GOAL));
            it.loops(1);
            robot.run(robot.drive.findWayTo(GOAL));
            it.loops(1);
            assertTrue(it.hardware.truePose().toString(), it.hardware.truePose().distanceTo(START) < 0.5);
            Command drives = robot.drive.sticks(() -> 0.5, () -> 0, () -> 0).robotCentric();
            robot.run(drives);
            it.loops(1);
            assertTrue(it.hardware.truePose().toString(), it.hardware.truePose().x > START.x + 10);
            robot.scheduler().cancel(drives);
            it.loops(1);
            robot.drive.setPose(it.hardware.truePose());
            robot.run(robot.drive.goTo(GOAL));
            it.loops(4);
            assertTrue(it.hardware.truePose().toString(), it.hardware.truePose().distanceTo(GOAL) < 1);
        }
    }

    /** A program asks for this in every loop. As soon as there is somewhere to go, the robot has to go there. */
    @Test
    public void waitsForAPlace() {
        for (boolean finds : new boolean[] {false, true}) {
            NotANumberTest it = new NotANumberTest();
            it.starts();
            Pose[] place = {null};
            Command goes = finds ? it.robot.drive.findWayTo(() -> place[0]) : it.robot.drive.goTo(() -> place[0]);
            for (int i = 0; i < 400; i++) {
                if (i == 50) assertTrue(it.hardware.truePose().toString(), it.hardware.truePose().distanceTo(START) < 0.5);
                if (i == 50) place[0] = new Pose(Double.NaN, 0, 0);
                if (i == 100) place[0] = GOAL;
                it.robot.run(goes);
                it.robot.loop();
                it.hardware.advance(0.01);
            }
            assertTrue(it.hardware.truePose().toString(), it.hardware.truePose().distanceTo(GOAL) < 1);
        }
    }

    @Test
    public void ownOdometry() {
        for (int i = 0; i < 4; i++) {
            NotANumberTest it = new NotANumberTest();
            OwnOdometry own = new OwnOdometry(it.hardware);
            it.robot = own;
            int kind = i;
            ignores("own odometry " + i, it, t -> {
                if (kind == 0) own.says = new Pose(Double.NaN, 0, 0);
                if (kind == 1) own.speed = new Twist(0, 0, Double.NaN);
                if (kind == 2) own.speed = new Twist(Double.POSITIVE_INFINITY, 0, 0);
                if (kind == 3) t.robot.loop(); // no time has passed since the last one
                if (kind != 3) t.loops(0.1);
                own.says = null;
                own.speed = null;
            });
        }
    }

    /** What would wait forever goes on at once. What gets done by itself needs no time limit. */
    @Test
    public void waits() {
        starts();
        Command wait = sequence(waitSeconds(Double.NaN), waitSeconds(() -> Double.NaN), robot.intake.in().timeout(Double.NaN));
        Command moves = robot.lift.to(12).timeout(Double.NaN);
        robot.run(together(wait, moves).named("all"));
        loops(0.2);
        assertFalse(wait.isRunning());
        assertTrue(moves.isRunning());
        loops(2.5);
        assertFalse(moves.isRunning());
        assertEquals(12, hardware.simMotor("lift").truePosition() / 100, 0.6);
    }

    /** The drivers and the log hear once which number it was. */
    @Test
    public void saysWhichNumber() {
        starts();
        robot.run(robot.lift.follow(() -> Double.NaN));
        robot.run(robot.drive.goTo(Double.NaN, 0, 0));
        robot.launcher.set(Double.POSITIVE_INFINITY);
        loops(0.5);
        String all = robot.problems().toString();
        for (String each : new String[] {"lift's goal is not a number (NaN)", "The place to drive to is not a number (NaN)",
                "launcher's speed is not a number (Infinity)"}) {
            assertEquals(all, 2, all.split(java.util.regex.Pattern.quote(each), -1).length);
        }
        assertEquals(all, 3, robot.problems().size());
    }

    @Test
    public void sticks() {
        ignores("forward", it -> it.robot.run(it.robot.drive.sticks(() -> Double.NaN, () -> 0, () -> 0)));
        ignores("turn", it -> it.robot.run(it.robot.drive.sticks(() -> 0.5, () -> 0, () -> Double.NaN)));
        ignores("speed", it -> it.robot.run(it.robot.drive.sticks(() -> 0.5, () -> 0, () -> 0).speed(() -> Double.NaN)));
        ignores("aimAt", it -> it.robot.run(it.robot.drive.sticks(() -> 0.5, () -> 0, () -> 0).aimAt(new Vec2(Double.NaN, 0))));
        ignores("aimAt nothing", it -> it.robot.run(it.robot.drive.sticks(() -> 0.5, () -> 0, () -> 0).aimAt(() -> null, 0)));
        ignores("wheelPowers", it -> it.robot.run(it.robot.drive.wheelPowers(() -> new double[] {Double.NaN, 0.3, 0.3, 0.3})));
    }

    /** A path is made before it is driven. So whoever makes it should hear about it, like about any other mistake in a path. */
    @Test
    public void paths() {
        Map<String, Runnable> all = new LinkedHashMap<>();
        all.put("start", () -> Path.from(new Pose(Double.NaN, 0, 0)).lineTo(10, 10).build());
        all.put("line", () -> Path.from(START).lineTo(Double.NaN, 10).build());
        all.put("curve", () -> Path.from(START).curveTo(0, Double.NaN, 10, 10).build());
        all.put("heading", () -> Path.from(START).lineTo(10, 10).turnTo(Double.NaN).build());
        all.put("line and heading", () -> Path.from(START).lineTo(10, 10, Double.NaN).build());
        all.put("through", () -> Path.from(START).through(new Vec2(0, 0), new Vec2(Double.POSITIVE_INFINITY, 0)).build());
        all.put("face", () -> Path.from(START).lineTo(10, 10).facePoint(0, Double.NaN).build());
        all.put("corner", () -> Path.from(START).lineTo(10, 10).cornerRadius(Double.NaN).build());
        all.put("do", () -> Path.from(START).lineTo(10, 10).doAt(Double.NaN, () -> {}).build());
        all.forEach((what, makes) -> {
            try {
                makes.run();
                fail(what);
            } catch (IllegalArgumentException e) {
                assertTrue(e.getMessage(), e.getMessage().contains("not a number"));
            }
        });
        assertFalse(Double.isNaN(Path.from(START).lineTo(10, 10).build().length()));
        try {
            Path.from(START).lineTo(1e7, 0); // dividing by next to nothing gives such places. This one would need more memory than there is
            fail();
        } catch (IllegalArgumentException e) {
            assertTrue(e.getMessage(), e.getMessage().contains("on no field"));
        }
    }
}
