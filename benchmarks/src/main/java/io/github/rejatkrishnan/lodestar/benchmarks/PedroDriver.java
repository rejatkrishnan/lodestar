package io.github.rejatkrishnan.lodestar.benchmarks;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.utils.SimTime;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.Odometry;
import java.util.Collections;
import java.util.Map;
import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;

/** Pedro Pathing's published library, tuned by its own Foresight Tuner. */
final class PedroDriver {
    /** Settings the tuner does not choose. A team that keeps working on its robot would try these. */
    static final class Settings {
        double maxBrakingPower = 0.2, brakeAggression = 1, maxPathSpeed = Double.POSITIVE_INFINITY;

        @Override
        public String toString() {
            return "maxBrakingPower " + maxBrakingPower + ", brakeAggression " + brakeAggression
                    + (maxPathSpeed < 1e6 ? ", maxPathSpeed " + maxPathSpeed : "");
        }
    }

    /** Four motors, driven exactly as Pedro Pathing's own Mecanum class drives them. */
    private static final class Mecanum implements Drivetrain {
        private final World world;
        private final io.github.rejatkrishnan.lodestar.control.Drivetrain motors;
        private final double[] last = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};

        Mecanum(World world, RobotCalibration calibration) {
            this.world = world;
            motors = world.hardware.drivetrain(new String[] {"fl", "fr", "bl", "br"}, calibration.motorReversed);
        }

        private static double[] mix(DrivePowers p) {
            double f = p.forward(), s = p.strafe(), t = p.turn();
            return new double[] {f - s - t, f + s + t, f + s - t, f - s + t};
        }

        @Override
        public void drive(DrivePowers powers, boolean manual) {
            world.config.floatAtZero = !manual;
            double[] w = mix(powers);
            double most = 1;
            for (double each : w) most = Math.max(most, Math.abs(each));
            boolean change = false;
            for (int i = 0; i < 4; i++) {
                w[i] /= most;
                // Its CachedMotor skips changes under 0.01, except to zero and full power.
                if (Double.isNaN(last[i]) || Math.abs(w[i] - last[i]) > 0.01 || (w[i] == 0 && last[i] != 0)
                        || (Math.abs(w[i]) == 1 && Math.abs(last[i]) != 1)) {
                    last[i] = w[i];
                    change = true;
                }
            }
            if (change) motors.setPowers(last[0], last[1], last[2], last[3]);
        }

        @Override
        public double maxScaling(DrivePowers current, DrivePowers delta) {
            double best = 1;
            double[] a = mix(current), b = mix(delta);
            for (int i = 0; i < 4; i++) {
                if (Math.abs(b[i]) < 1e-9) continue;
                double up = (1 - a[i]) / b[i], down = (-1 - a[i]) / b[i];
                if (up >= 0 && up < best) best = up;
                if (down >= 0 && down < best) best = down;
            }
            return Math.max(0, Math.min(1, best));
        }

        @Override
        public void stop() {
            stop(true);
        }

        @Override
        public void stop(boolean brake) {
            world.config.floatAtZero = !brake;
            java.util.Arrays.fill(last, 0);
            motors.setPowers(0, 0, 0, 0);
        }

        @Override
        public Map<String, Object> debug() {
            return Collections.emptyMap();
        }

        @Override
        public double interpolateVelocity(double xRadius, double yRadius, double theta) {
            return 1 / (Math.abs(Math.cos(theta)) / xRadius + Math.abs(Math.sin(theta)) / yRadius);
        }
    }

    /** The same simulated Pinpoint that Lodestar gets, with the same calibration. */
    private static final class Pinpoint implements Localizer {
        private final World world;
        private final Odometry odometry;
        private final Runnable afterLoop;
        private Pose zero = Pose.of(0, 0, 0), start = Pose.of(0, 0, 0);
        private MotionState state = MotionState.zero();
        boolean timePasses = true;

        Pinpoint(World world, RobotCalibration calibration, Runnable afterLoop) {
            this.world = world;
            this.afterLoop = afterLoop;
            odometry = world.hardware.pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR, calibration);
            odometry.update();
        }

        @Override
        public void setPose(com.pedropathing.math.Pose pose) {
            zero = odometry.pose();
            start = new Pose(pose.x(), pose.y(), pose.heading());
            read();
        }

        @Override
        public MotionState state() {
            return state;
        }

        /** One loop: the powers set last time act for a while, and then the sensors are read. */
        @Override
        public void update() {
            if (timePasses) world.advance();
            if (afterLoop != null) afterLoop.run();
            odometry.update();
            read();
        }

        private void read() {
            Pose raw = odometry.pose();
            double turn = start.heading - zero.heading, c = Math.cos(turn), s = Math.sin(turn);
            double dx = raw.x - zero.x, dy = raw.y - zero.y;
            Pose p = new Pose(start.x + dx * c - dy * s, start.y + dx * s + dy * c, raw.heading + turn);
            Twist v = odometry.velocity();
            state = MotionState.ofTwist(
                    new com.pedropathing.math.Pose(p.x, p.y, p.heading), new com.pedropathing.math.Twist(v.vx, v.vy, v.omega));
        }

        @Override
        public void reset() {
            setPose(com.pedropathing.math.Pose.zero());
        }
    }

    private final RobotCalibration odometryCalibration;
    final Map<String, Double> tuned;
    Settings settings = new Settings();
    double tuningSeconds;

    /** @param calibration where the odometry wheels are and which motors are backward, which both share */
    PedroDriver(World workshop, RobotCalibration calibration) {
        odometryCalibration = calibration;
        SimTime.clock = workshop::seconds;
        SimTime.passTime = workshop::advance;
        workshop.hardware.place(Pose.of(0, 0, 0));
        ForesightTuner tuner = new ForesightTuner(
                h -> new Pinpoint(workshop, calibration, null), h -> new Mecanum(workshop, calibration));
        try {
            tuner.run();
        } catch (InterruptedException e) {
            throw new IllegalStateException(e);
        }
        tuned = tuner.results;
        tuningSeconds = workshop.seconds();
    }

    /** Exactly the configuration the tuner prints for teams to paste into their code. */
    private Foresight algorithm() {
        return new Foresight(new ForesightConfig(c -> {
            c.forwardTranslational.set(Controller.piecewise(Controller.proportional(get("forwardTranslational Secondary kP")))
                    .put(2.5, Controller.proportional(get("forwardTranslational Primary kP"))));
            c.strafeTranslational.set(Controller.piecewise(Controller.proportional(get("strafeTranslational Secondary kP")))
                    .put(2.5, Controller.proportional(get("strafeTranslational Primary kP"))));
            c.coast.set(Controller.proportionalFeedforward(get("coast kV")));
            c.brake.set(Controller.proportionalFeedforward(get("brake kV")));
            c.headingFeedback.set(Controller.proportional(get("heading kP")));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(
                    get("headingBrakingLinearCoefficient"), get("headingBrakingQuadraticCoefficient")));
            c.linearBrakeCoefficients.set(Matrix.diag(
                    get("forwardBrakingLinearCoefficient"), get("strafeBrakingLinearCoefficient")));
            c.quadraticBrakeCoefficients.set(Matrix.diag(
                    get("forwardBrakingQuadraticCoefficient"), get("strafeBrakingQuadraticCoefficient")));
            c.maxAchievableForwardVelocity.set(get("maxAchievableForwardVelocity"));
            c.maxAchievableStrafeVelocity.set(get("maxAchievableStrafeVelocity"));
            c.naturalForwardDeceleration.set(get("naturalForwardDeceleration"));
            c.naturalStrafeDeceleration.set(get("naturalStrafeDeceleration"));
            c.maxBrakingPower.set(settings.maxBrakingPower);
            c.brakeAggression.set(settings.brakeAggression);
            c.maxPathSpeed.set(settings.maxPathSpeed);
        }));
    }

    private double get(String name) {
        return tuned.get(name);
    }

    Run drive(Route route, World world) {
        SimTime.clock = world::seconds;
        Pose from = route.lodestar.start();
        world.hardware.place(from);
        Pinpoint pinpoint = new Pinpoint(world, odometryCalibration, null);
        Mecanum mecanum = new Mecanum(world, odometryCalibration);
        Follower follower = new Follower(pinpoint, mecanum, algorithm());
        follower.setPose(new com.pedropathing.math.Pose(from.x, from.y, from.heading));
        for (int i = 0; i < 10; i++) follower.update(0.01);
        Run run = new Run(world, route.lodestar);
        double last = world.seconds();
        pinpoint.timePasses = false;
        long before = System.nanoTime();
        follower.follow(route.pedro);
        follower.update(0);
        run.startMicros = (System.nanoTime() - before) / 1e3;
        long busy = 0;
        int loops = 0;
        while (true) {
            world.advance();
            if (!run.look()) break;
            double now = world.seconds();
            before = System.nanoTime();
            follower.update(now - last);
            busy += System.nanoTime() - before;
            loops++;
            last = now;
        }
        run.loopMicros = busy / 1e3 / loops;
        mecanum.stop();
        return run;
    }
}
