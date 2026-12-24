package io.github.rejatkrishnan.lodestar.benchmarks;

import com.pedropathing.follower.Follower;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.control.Drivetrain;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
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
        PedroPosition position = position(world, () -> {
            if (!ready[0]) world.advance();
        });
        Follower follower = new Follower(position, wheels(world), tuned.algorithm(settings.maxBrakingPower, settings.brakeAggression));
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
