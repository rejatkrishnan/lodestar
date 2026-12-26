package io.github.rejatkrishnan.lodestar.benchmarks;

import io.github.rejatkrishnan.lodestar.Drive;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.control.Tuning;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.tuning.AutoTuner;
import java.lang.reflect.Field;
import org.firstinspires.ftc.teamcode.race.Route;

/** Lodestar, tuned by its own auto-tuner. */
final class LodestarDriver {
    private static final class Robot extends LodestarRobot {
        Robot(boolean twoWheels) {
            motors("fl", "fr", "bl", "br");
            if (twoWheels) twoWheels(PedroTwoWheels.AHEAD, PedroTwoWheels.ASIDE, OdometryPod.GOBILDA_4_BAR);
            else pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            hideDashboard();
        }
    }

    final RobotCalibration calibration;
    double tuningSeconds;

    /** The setting for how hard to brake. The default is what teams get when they change nothing. */
    double grip = new Tuning().grip;

    private final boolean twoWheels;

    LodestarDriver(World workshop) {
        this(workshop, false);
    }

    /** @param twoWheels true for two odometry wheels in the encoder ports of a hub, in place of a Pinpoint */
    LodestarDriver(World workshop, boolean twoWheels) {
        this.twoWheels = twoWheels;
        Robot robot = new Robot(twoWheels);
        robot.connect(workshop.hardware);
        AutoTuner tuner = new AutoTuner(robot);
        while (!tuner.step()) workshop.advance();
        if (tuner.result() == null) throw new IllegalStateException(tuner.problem());
        calibration = tuner.result();
        for (String line : tuner.summary()) System.out.println("  " + line);
        tuningSeconds = workshop.seconds();
    }

    /** Nobody has switched this robot on before. Otherwise it would know from its last drive which motors have other cables. */
    private static void switchOn() {
        try {
            Field memory = Drive.class.getDeclaredField("rememberedTuning");
            memory.setAccessible(true);
            memory.set(null, null);
        } catch (ReflectiveOperationException e) {
            throw new IllegalStateException(e);
        }
    }

    Run drive(Route route, World world) {
        switchOn();
        world.hardware.saveCalibration(calibration);
        world.hardware.place(route.lodestar.start());
        Robot robot = new Robot(twoWheels);
        robot.connect(world.hardware);
        robot.tuning().grip = grip;
        robot.drive.setPose(route.lodestar.start());
        for (int i = 0; i < 10; i++) {
            robot.loop();
            world.advance();
        }
        Command follow = robot.drive.follow(route.lodestar); // during INIT
        Run run = new Run(world, route.lodestar);
        long before = System.nanoTime();
        robot.run(follow);
        robot.loop();
        run.startMicros = (System.nanoTime() - before) / 1e3;
        long busy = 0;
        int loops = 0;
        while (true) {
            world.advance();
            if (!run.look()) break;
            before = System.nanoTime();
            robot.loop();
            busy += System.nanoTime() - before;
            loops++;
        }
        run.loopMicros = busy / 1e3 / loops;
        robot.close();
        return run;
    }
}
