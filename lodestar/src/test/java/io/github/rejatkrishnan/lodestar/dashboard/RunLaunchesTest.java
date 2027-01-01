package io.github.rejatkrishnan.lodestar.dashboard;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.TestRobot;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.sim.MemoryLogs;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.sim.SimMotor;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import org.junit.Test;

/** Simulated launchers lose some speed whenever a ball leaves them. The log of a run has to show each of these balls, and nothing else. */
public class RunLaunchesTest {
    private static final Pose START = Pose.of(48, -48, 90);

    private static final class Robot extends LodestarRobot {
        final Flywheel launcher = add(new Flywheel("launcher")), other = add(new Flywheel("other"));

        Robot() {
            motors("fl", "fr", "bl", "br");
            pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            size(16, 15);
            hideDashboard();
        }
    }

    /** A robot with a launcher. A test says what it does, and when a ball leaves. */
    private static final class Run {
        final SimHardware hardware;
        final Robot robot = new Robot();
        final SimMotor wheel;
        final Random random;

        /** When each ball left, in seconds after START, how fast the wheel turned then, and how much speed the ball took, in RPM. */
        final List<double[]> balls = new ArrayList<>();
        private final MemoryLogs logs = new MemoryLogs(1);
        private final double began;

        /** @param heavy how long the wheel needs to get to two thirds of its speed, in seconds */
        Run(double heavy, int day) {
            hardware = new SimHardware(new SimConfig(), day);
            random = new Random(day);
            hardware.logs = logs;
            hardware.saveCalibration(TestRobot.tunedOnce());
            robot.connect(hardware);
            wheel = hardware.simMotor("launcher");
            wheel.timeConstant = heavy;
            hardware.place(START);
            for (int i = 0; i < 900 && !robot.loopBeforeStart(true); i++) hardware.advance(0.01);
            robot.drive.setPose(START);
            robot.started(true);
            began = hardware.sim.seconds();
        }

        double seconds() {
            return hardware.sim.seconds() - began;
        }

        void goesOn(double seconds) {
            for (double until = seconds() + seconds; seconds() < until; ) {
                robot.loop();
                hardware.advance(0.009 + 0.006 * random.nextDouble());
            }
        }

        void launches(int count, double apart) {
            for (int i = 0; i < count; i++) {
                double share = 0.05 + 0.03 * random.nextDouble(), rpm = wheel.trueSpeed() * 60 / 28;
                balls.add(new double[] {seconds(), rpm, share * rpm});
                wheel.disturb(share);
                goesOn(apart);
            }
        }

        RunLaunches found() {
            robot.close();
            return new RunReport(new RunTable(logs.read(logs.names().get(0))), null).launches;
        }
    }

    @Test
    public void findsEveryBallAndHowFastTheWheelTurned() {
        int day = 0;
        for (double heavy : new double[] {0.4, 0.8, 1.5}) {
            for (double rpm : new double[] {2400, 3400}) {
                Run run = new Run(heavy, ++day);
                run.robot.run(run.robot.launcher.spin(rpm));
                run.goesOn(3);
                run.launches(4, 0.45);
                run.robot.run(run.robot.drive.follow(Path.from(START).lineTo(48, -20).build()));
                run.goesOn(2.5);
                run.launches(3, 0.6);
                RunLaunches found = run.found();
                String which = "A wheel with " + heavy + " s at " + rpm + " RPM: ";
                assertEquals("launcher", found.wheel.name);
                assertEquals(which, 2, found.sets.size());
                assertEquals(which, 4, found.sets.get(0).size());
                assertEquals(which, 3, found.sets.get(1).size());
                for (int i = 0; i < 7; i++) {
                    RunLaunches.Ball ball = found.balls().get(i);
                    double[] real = run.balls.get(i);
                    String each = which + "ball " + (i + 1);
                    assertEquals(each, real[1], ball.rpm, 30);
                    assertEquals(each, rpm, ball.goal, 1);
                    // The log has one number per loop, and a light wheel has some of its speed back by then.
                    assertEquals(each, real[2], ball.lost, (heavy < 0.5 ? 0.8 : 0.5) * real[2]);
                    assertTrue(each, ball.to > ball.row && ball.back > 0 && ball.back < 0.5);
                }
            }
        }
    }

    @Test
    public void findsNoBallsWhereNoneHasLeft() {
        for (int day = 1; day <= 12; day++) {
            Run run = new Run(new double[] {0.25, 0.4, 0.7, 1.5}[day % 4], day);
            Flywheel launcher = run.robot.launcher;
            run.robot.run(launcher.spin(3000));
            run.goesOn(2.5);
            run.robot.run(launcher.spin(2200));
            run.robot.run(run.robot.drive.follow(Path.from(START).lineTo(48, -10).build()));
            run.goesOn(2);
            // A launcher that gets faster the further away it is.
            for (int i = 0; i < 40; i++) {
                run.robot.run(launcher.spin(2200 + 25 * (i < 20 ? i : 40 - i)));
                run.goesOn(0.05);
            }
            run.robot.run(launcher.spin(3000));
            run.goesOn(2);
            run.robot.run(launcher.off());
            run.goesOn(2);
            RunLaunches found = run.found();
            assertNull(found.wheel);
            assertEquals(0, found.balls().size());
        }
    }

    /** Some robots have a wheel on each side of the ball, or one that only brings the balls. */
    @Test
    public void countsEachBallOnceIfSeveralWheelsFeelIt() {
        Run run = new Run(0.8, 5);
        SimMotor second = run.hardware.simMotor("other");
        second.timeConstant = 0.8;
        run.robot.run(run.robot.launcher.spin(3200));
        run.robot.run(run.robot.other.spin(3200));
        run.goesOn(3);
        for (int i = 0; i < 3; i++) {
            second.disturb(0.06);
            run.launches(1, 0.5);
        }
        assertEquals(3, run.found().balls().size());
    }
}
