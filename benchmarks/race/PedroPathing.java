package org.firstinspires.ftc.teamcode.race;

import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.hardware.MotorIO;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;

/** Lets Pedro Pathing drive the robot, with the same motors and the same odometry that Lodestar uses. */
public final class PedroPathing {
    private final LodestarRobot robot;
    private final RobotHardware hardware;
    private final MotorIO[] motors = new MotorIO[4];
    private boolean braking = true; // how Lodestar leaves them

    /** @param robot a robot that is connected */
    public PedroPathing(LodestarRobot robot) {
        this.robot = robot;
        hardware = robot.hardware();
        if (hardware.isSimulated()) return;
        for (int i = 0; i < 4; i++) motors[i] = hardware.motor(robot.motorNames()[i]);
    }

    /** Whether the wheels brake at zero power. Pedro Pathing lets them roll while it follows a path. */
    void brake(boolean on) {
        if (on == braking) return;
        braking = on;
        if (hardware instanceof SimHardware) ((SimHardware) hardware).sim.config.floatAtZero = !on;
        for (MotorIO each : motors) if (each != null) each.setBrake(on);
    }

    /** Follows a path with Pedro Pathing, and then holds its end until something stops this command. */
    public Command follow(Path path, Algorithm algorithm) {
        return new Command() {
            private final double[] powers = new double[4];
            private final Command turnWheels = robot.drive.wheelPowers(() -> powers);
            private final PedroPosition position = new PedroPosition(robot.drive.odometry(), () -> {}); // Lodestar has read it already
            private Follower follower;
            private double last;

            @Override
            protected void start() {
                PedroWheels wheels = new PedroWheels((now, brakes) -> {
                    brake(brakes);
                    System.arraycopy(now, 0, powers, 0, 4);
                });
                position.setPose(PedroPosition.pedro(robot.pose()));
                follower = new Follower(position, wheels, algorithm);
                follower.follow(path);
                last = 0;
                startChild(turnWheels);
            }

            @Override
            protected void run() {
                double now = elapsed();
                follower.update(now - last);
                last = now;
                if (robot.drive.isBlind()) follower.drivetrain.stop(); // it would drive on without knowing where it is
                stepChild(turnWheels);
            }

            @Override
            protected void end(boolean interrupted) {
                endChild(turnWheels, interrupted);
                brake(true);
            }
        }.needs(robot.drive).named("Pedro Pathing");
    }
}
