package io.github.rejatkrishnan.lodestar.benchmarks;

import com.acmerobotics.roadrunner.MotorFeedforward;
import com.acmerobotics.roadrunner.Profiles;
import com.acmerobotics.roadrunner.TimeProfile;
import com.acmerobotics.roadrunner.TimeTrajectory;
import com.acmerobotics.roadrunner.Vector2d;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.function.DoubleConsumer;
import java.util.function.ToDoubleFunction;

/**
 * Tunes Road Runner by the steps of its guide, https://rr.brott.dev/docs/v1-0/tuning/, for a robot with a Pinpoint. In three of them the
 * robot pushes harder and harder while its speed is written down, and a line through the readings gives the numbers. Then somebody turns
 * numbers by hand until the robot drives as it should, and here a program does that for them: it takes the ones that are best.
 */
final class RoadRunnerTuning {
    /** Its ramps get that much stronger each second, up to that much. */
    private static final double POWER_PER_SECOND = 0.1, MOST_POWER = 0.9;

    /** "Stop it near the edge of the tiles." A field has six of them, and the robot is as long as one and a half. */
    private static final double ROOM = 100;

    /** The length of its two last tuning drives. */
    private static final double DISTANCE = 64;

    private static final double[] GAINS = {1, 2, 3, 4, 5, 6, 8, 10, 12, 14, 16, 18, 20};

    private final RoadRunnerDriver driver;
    private final World world;
    private RoadRunnerDriver.Robot robot;

    RoadRunnerTuning(RoadRunnerDriver driver, World world) {
        this.driver = driver;
        this.world = world;
    }

    RoadRunnerDriver.Measured measure() {
        RoadRunnerDriver.Measured m = new RoadRunnerDriver.Measured();
        // ForwardRampLogger: volts against speed.
        List<double[]> forward = ramp(p -> robot.powers(p, p, p, p), v -> v.vx);
        double[] line = fit(forward);
        m.kV = line[0];
        m.kS = line[1];
        // LateralRampLogger: how much of the wheels' speed is left when it strafes. Its page divides, so we do, too.
        List<double[]> left = ramp(p -> robot.powers(-p, p, -p, p), v -> v.vy);
        m.lateralMultiplier = 1 / slope(expected(left, m), left);
        // AngularRampLogger: the wheels' speed for each radian per second. For mecanum wheels this is half of what its page shows, because
        // the page doubles it, and its MecanumKinematics want it as it is.
        List<double[]> turn = ramp(p -> robot.powers(-p, -p, p, p), v -> v.omega);
        double[] wheels = expected(turn, m);
        double sum = 0, squares = 0;
        for (int i = 0; i < wheels.length; i++) {
            sum += wheels[i] * turn.get(i)[0];
            squares += turn.get(i)[0] * turn.get(i)[0];
        }
        m.trackWidth = sum / squares;
        // ManualFeedforwardTuner: kA, until the speed of the robot lies on the one that it should have.
        double best = Double.MAX_VALUE, kA = 0;
        for (double a = 0; a <= 0.06; a += 0.002) {
            m.kA = a;
            double off = feedforward(m);
            if (off < best) {
                best = off;
                kA = a;
            }
        }
        m.kA = kA;
        return m;
    }

    /**
     * ManualFeedbackTuner: the robot drives ahead and back, and somebody nudges it. "Tune one at a time, start around 1, and skip the
     * velocity gains." Each gain is raised for as long as the robot gets back to its line clearly better.
     */
    void gains() {
        RoadRunnerDriver.Settings s = driver.settings;
        s.axialGain = s.lateralGain = s.headingGain = 1;
        s.axialGain = best(g -> s.axialGain = g, 15, 0, 0);
        s.lateralGain = best(g -> s.lateralGain = g, 0, 15, 0);
        s.headingGain = best(g -> s.headingGain = g, 0, 0, 1.5);
    }

    private double best(DoubleConsumer gain, double ahead, double aside, double turn) {
        double[] off = new double[GAINS.length];
        for (int i = 0; i < GAINS.length; i++) {
            gain.accept(GAINS[i]);
            off[i] = nudged(ahead, aside, turn);
        }
        double least = Arrays.stream(off).min().getAsDouble();
        for (int i = 0; i < GAINS.length; i++) if (off[i] < 1.1 * least) return GAINS[i];
        throw new IllegalStateException();
    }

    // ---- The ramps ----------------------------------------------------------------------------------------------

    /** @return speed and volts, over and over, while the robot pushes harder and harder until there is no more room */
    private List<double[]> ramp(DoubleConsumer push, ToDoubleFunction<Twist> speed) {
        putDown();
        List<double[]> all = new ArrayList<>();
        double began = world.seconds();
        while (world.truePose().distanceTo(Pose.ZERO) < ROOM && world.seconds() - began < 12) {
            double power = Math.min(POWER_PER_SECOND * (world.seconds() - began), MOST_POWER);
            push.accept(power);
            double volts = world.hardware.sim.voltage();
            world.advance();
            robot.read();
            all.add(new double[] {speed.applyAsDouble(robot.twist()), power * volts});
        }
        robot.powers(0, 0, 0, 0);
        // As its guide says, the readings that don't lie on the line are left out: here those from before the robot rolls.
        double most = all.stream().mapToDouble(r -> Math.abs(r[0])).max().orElse(0);
        all.removeIf(r -> r[0] < 0.1 * most);
        return all;
    }

    /** Somebody carries the robot back to its start. */
    private void putDown() {
        for (int i = 0; i < 100; i++) world.advance();
        world.hardware.place(Pose.ZERO);
        robot = driver.new Robot(world);
        for (int i = 0; i < 10; i++) {
            world.advance();
            robot.read();
        }
        robot.setPose(Pose.ZERO);
    }

    /** The line through the points. @return its slope, and where it begins */
    private static double[] fit(List<double[]> points) {
        double x = 0, y = 0, xx = 0, xy = 0;
        int n = points.size();
        for (double[] p : points) {
            x += p[0] / n;
            y += p[1] / n;
        }
        for (double[] p : points) {
            xx += (p[0] - x) * (p[0] - x);
            xy += (p[0] - x) * (p[1] - y);
        }
        return new double[] {xy / xx, y - x * xy / xx};
    }

    /** The speed that the wheels should have with these volts. */
    private static double[] expected(List<double[]> points, RoadRunnerDriver.Measured m) {
        return points.stream().mapToDouble(p -> (p[1] - m.kS) / m.kV).toArray();
    }

    private static double slope(double[] x, List<double[]> y) {
        double xx = 0, xy = 0;
        for (int i = 0; i < x.length; i++) {
            xx += x[i] * x[i];
            xy += x[i] * y.get(i)[0];
        }
        return xy / xx;
    }

    // ---- By hand ----------------------------------------------------------------------------------------------------

    /** Drives ahead and back without looking where it is. @return how far its speed is from the right one, root mean square */
    private double feedforward(RoadRunnerDriver.Measured m) {
        RoadRunnerDriver.Settings s = driver.settings;
        TimeProfile profile = new TimeProfile(
                Profiles.constantProfile(DISTANCE, 0, s.maxWheelVel, s.minProfileAccel, s.maxProfileAccel).baseProfile);
        MotorFeedforward feedforward = new MotorFeedforward(m.kS, m.kV, m.kA);
        putDown();
        double squares = 0;
        int count = 0;
        for (int way = 1; way >= -1; way -= 2) {
            double began = world.seconds();
            while (world.seconds() - began <= profile.duration) {
                double t = world.seconds() - began, v = way * profile.get(t).get(1), a = way * profile.get(t).get(2);
                double power = feedforward.compute(v, a) / world.hardware.sim.voltage();
                robot.powers(power, power, power, power);
                world.advance();
                robot.read();
                double off = robot.twist().vx - v;
                squares += off * off;
                count++;
            }
        }
        return Math.sqrt(squares / count);
    }

    /**
     * Drives ahead and back like {@link #feedforward}, but by where it is, and gets a nudge on each of the two ways.
     *
     * @return how far it is from where it should be, root mean square. A degree counts like a sixth of an inch, because that is how far it
     *     moves a corner of the robot.
     */
    private double nudged(double ahead, double aside, double turn) {
        putDown();
        double squares = 0;
        int count = 0;
        Pose from = Pose.ZERO, to = new Pose(DISTANCE, 0, 0);
        for (int way = 0; way < 2; way++) {
            TimeTrajectory line = driver.plan(from, 0, new double[] {to.x, to.y});
            RoadRunnerDriver.Follow follow = driver.new Follow(robot, line);
            double began = world.seconds();
            boolean nudged = false;
            while (follow.run()) {
                double t = world.seconds() - began;
                if (!nudged && t > 0.4 * line.duration) {
                    world.hardware.sim.bump(ahead, aside, turn);
                    nudged = true;
                }
                Pose is = world.truePose();
                Vector2d should = line.get(t).value().position;
                double degrees = Math.toDegrees(is.heading);
                squares += Math.pow(is.x - should.x, 2) + Math.pow(is.y - should.y, 2) + Math.pow(degrees / 6, 2);
                count++;
                world.advance();
            }
            Pose next = from;
            from = to;
            to = next;
        }
        return Math.sqrt(squares / count);
    }
}
