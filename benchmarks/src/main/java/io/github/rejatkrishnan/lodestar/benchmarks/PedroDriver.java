package io.github.rejatkrishnan.lodestar.benchmarks;

import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.control.Drivetrain;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import org.firstinspires.ftc.teamcode.race.PedroPosition;
import org.firstinspires.ftc.teamcode.race.PedroTuning;
import org.firstinspires.ftc.teamcode.race.PedroWheels;
import org.firstinspires.ftc.teamcode.race.Route;
import org.firstinspires.ftc.teamcode.race.tuner.Time;

/** Pedro Pathing's published library, tuned by its own Foresight Tuner. */
final class PedroDriver {
    /** Settings the tuner does not choose. A team that keeps working on its robot would try these. */
    static final class Settings {
        double maxBrakingPower = 0.2, brakeAggression = 1;

        @Override
        public String toString() {
            return "maxBrakingPower " + maxBrakingPower + ", brakeAggression " + brakeAggression;
        }
    }

    private final RobotCalibration calibration;
    final PedroTuning tuned;
    Settings settings = new Settings();
    double tuningSeconds;

    /**
     * What the FTC SDK's driver hands over for a Pinpoint that no longer answers. For firmware 1 and 2 it is the last values again
     * and again, and for newer ones it is zeros.
     */
    boolean zerosWhenLost;

    /** True for two odometry wheels in the encoder ports of a hub, in place of a Pinpoint. */
    boolean twoWheels;

    /** @param calibration where the odometry wheels are and which motors are backward, which both share */
    PedroDriver(World workshop, RobotCalibration calibration) {
        this.calibration = calibration;
        Time.clock = workshop::seconds;
        Time.pass = workshop::advance;
        workshop.hardware.place(Pose.ZERO);
        try {
            tuned = PedroTuning.measure(position(workshop, workshop::advance), wheels(workshop), step -> {});
        } catch (InterruptedException e) {
            throw new IllegalStateException(e);
        }
        tuningSeconds = workshop.seconds();
    }

    /** The same simulated Pinpoint that Lodestar gets, with the same calibration. */
    private PedroPosition position(World world, Runnable beforeReading) {
        io.github.rejatkrishnan.lodestar.localization.Odometry pinpoint =
                world.hardware.pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR, calibration);
        pinpoint.update();
        return new PedroPosition(pinpoint, () -> {
            beforeReading.run();
            pinpoint.update();
        });
    }

    /**
     * Pedro Pathing's class for the Pinpoint takes every value as it comes. While the Pinpoint does not answer, these are zeros, or the last
     * values. If it was without power, it then begins to count from zero. A real one has also forgotten where its wheels sit and how they
     * count. This one has not.
     */
    private static final class AsItComes implements Localizer {
        private final PedroPosition position;
        private final World world;
        private final boolean zeros;
        private Pose zero; // where it began to count again

        AsItComes(PedroPosition position, World world, boolean zeros) {
            this.position = position;
            this.world = world;
            this.zeros = zeros;
        }

        @Override
        public MotionState state() {
            if (!world.inTrouble) return position.state();
            if (world.trouble != World.Trouble.HUB_WITHOUT_POWER || !world.hubIsBack()) {
                return zeros ? MotionState.zero() : position.state();
            }
            if (zero == null) zero = world.truePose();
            Pose now = world.truePose().relativeTo(zero);
            Twist v = world.hardware.sim.trueVelocity();
            return MotionState.ofTwist(new com.pedropathing.math.Pose(now.x, now.y, now.heading),
                    new com.pedropathing.math.Twist(v.vx, v.vy, v.omega));
        }

        @Override
        public void update() {
            position.update();
        }

        @Override
        public void setPose(com.pedropathing.math.Pose pose) {
            position.setPose(pose);
        }

        @Override
        public void reset() {
            position.reset();
        }
    }

    private PedroWheels wheels(World world) {
        Drivetrain motors = world.hardware.drivetrain(new String[] {"fl", "fr", "bl", "br"}, calibration.motorReversed);
        return new PedroWheels((powers, brakes) -> {
            world.config.floatAtZero = !brakes;
            motors.setPowers(powers[0], powers[1], powers[2], powers[3]);
        });
    }

    Run drive(Route route, World world) {
        Time.clock = world::seconds;
        Pose from = route.lodestar.start();
        world.hardware.place(from);
        boolean[] ready = {false};
        Runnable beforeReading = () -> {
            if (!ready[0]) world.advance();
        };
        Localizer seen = twoWheels ? new PedroTwoWheels(world, calibration, beforeReading)
                : new AsItComes(position(world, beforeReading), world, zerosWhenLost);
        Follower follower = new Follower(seen, wheels(world), tuned.algorithm(settings.maxBrakingPower, settings.brakeAggression));
        follower.setPose(new com.pedropathing.math.Pose(from.x, from.y, from.heading));
        for (int i = 0; i < 10; i++) follower.update(0.01);
        ready[0] = true;
        Run run = new Run(world, route.lodestar);
        double last = world.seconds();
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
        follower.drivetrain.stop();
        return run;
    }
}
