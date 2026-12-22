package io.github.rejatkrishnan.lodestar.benchmarks;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.tuning.AutoTuner;

/** Lodestar, tuned by its own auto-tuner and otherwise left alone. */
final class LodestarDriver {
    private static final class Robot extends LodestarRobot {
        Robot() {
            motors("fl", "fr", "bl", "br");
            pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            noDashboard();
            adjust.accept(tuning());
        }
    }

    static java.util.function.Consumer<io.github.rejatkrishnan.lodestar.control.Tuning> adjust = t -> {};

    final RobotCalibration calibration;
    double tuningSeconds;

    LodestarDriver(World workshop) {
        Robot robot = new Robot();
        robot.connect(workshop.hardware);
        AutoTuner tuner = new AutoTuner(robot);
        while (!tuner.step()) workshop.advance();
        if (tuner.result() == null) throw new IllegalStateException(tuner.problem());
        calibration = tuner.result();
        for (String line : tuner.summary()) System.out.println("  " + line);
        tuningSeconds = workshop.seconds();
    }

    Run drive(Route route, World world) {
        world.hardware.saveCalibration(calibration);
        world.hardware.place(route.lodestar.start());
        Robot robot = new Robot();
        robot.connect(world.hardware);
        robot.drive.setPose(route.lodestar.start());
        for (int i = 0; i < 10; i++) {
            robot.loop();
            world.advance();
        }
        robot.run(robot.drive.follow(route.lodestar));
        Run run = new Run(world, route.lodestar);
        do {
            robot.loop();
            world.advance();
        } while (run.look());
        robot.close();
        return run;
    }
}
