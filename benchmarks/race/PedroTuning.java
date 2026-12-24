package org.firstinspires.ftc.teamcode.race;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Commands;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.Odometry;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Properties;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import org.firstinspires.ftc.teamcode.race.tuner.ForesightTuner;
import org.firstinspires.ftc.teamcode.race.tuner.Time;
import org.firstinspires.ftc.teamcode.race.tuner.TuningOpMode;

/** What Pedro Pathing's own tuner has measured. */
public final class PedroTuning {
    private final Map<String, Double> numbers;

    private PedroTuning(Map<String, Double> numbers) {
        this.numbers = numbers;
    }

    /**
     * Runs the tuner, which drives the robot.
     *
     * @param beforeEach is told the name of each step before it begins
     */
    public static PedroTuning measure(PedroPosition position, PedroWheels wheels, Consumer<String> beforeEach)
            throws InterruptedException {
        ForesightTuner tuner = new ForesightTuner(h -> position, h -> wheels) {
            @Override
            protected <T> T runOpMode(TuningOpMode<T> step) throws InterruptedException {
                beforeEach.accept(step.name);
                return super.runOpMode(step);
            }
        };
        tuner.run();
        return new PedroTuning(tuner.results);
    }

    /**
     * Runs the tuner on a robot that has been tuned with Lodestar. Between the steps, Lodestar drives the robot to where the next one
     * has enough room, so that nobody has to carry it. In all it needs 8 by 4 feet. At first it has to stand in the middle and look
     * along the longer side.
     *
     * @param pass lets time pass, once per loop
     * @param stopped says when somebody has pressed STOP
     * @param say is told the name of each step before it begins
     */
    static PedroTuning measure(LodestarRobot robot, Runnable pass, BooleanSupplier stopped, Consumer<String> say)
            throws InterruptedException {
        Time.clock = robot.hardware().clock();
        Time.pass = pass;
        Time.stopped = stopped;
        PedroPathing pedro = new PedroPathing(robot);
        Odometry odometry = robot.drive.odometry();
        PedroPosition position = new PedroPosition(odometry, () -> {
            pass.run();
            robot.hardware().beginLoop();
            odometry.update();
        });
        PedroWheels wheels = new PedroWheels((powers, brakes) -> {
            pedro.brake(brakes);
            robot.drive.wheels().setPowers(powers[0], powers[1], powers[2], powers[3]);
        });
        return measure(position, wheels, step -> {
            say.accept(step);
            pedro.brake(true);
            Command ready = Commands.sequence(robot.drive.stop(), Commands.waitSeconds(0.5), robot.drive.goTo(startOf(step)),
                    Commands.waitSeconds(0.5), robot.drive.stop());
            robot.run(ready);
            do {
                pass.run();
                robot.loop();
            } while (robot.scheduler().isRunning(ready) && !stopped.getAsBoolean());
        });
    }

    /**
     * Where each step begins. The longest ones drive 48 inches at full power, ahead or to the left, and then roll on. For those that
     * go to the left the robot turns first, so all of them go the same way over the floor.
     */
    private static Pose startOf(String step) {
        if (step.startsWith("Heading")) return Pose.ZERO;
        double before = step.endsWith("Braking") ? 25 : 30; // these two also come back, and roll on behind their start
        return Pose.of(-before, 0, step.contains("Strafe") ? -90 : 0);
    }

    public Map<String, Double> numbers() {
        return numbers;
    }

    /**
     * The algorithm, set up exactly as the tuner tells teams to.
     *
     * @param brakingPower {@code maxBrakingPower}, which the tuner leaves at 0.2
     * @param aggression {@code brakeAggression}, which it leaves at 1
     */
    public Foresight algorithm(double brakingPower, double aggression) {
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
            c.maxBrakingPower.set(brakingPower);
            c.brakeAggression.set(aggression);
        }));
    }

    private double get(String name) {
        Double number = numbers.get(name);
        if (number == null) throw new IllegalStateException("Pedro Pathing's tuning has no \"" + name + "\". Tune it again.");
        return number;
    }

    // ---- In a file on the robot --------------------------------------------------------------------------------

    void save(File file) throws IOException {
        Properties all = new Properties();
        for (Map.Entry<String, Double> each : numbers.entrySet()) all.setProperty(each.getKey(), Double.toString(each.getValue()));
        file.getParentFile().mkdirs();
        try (OutputStream out = new FileOutputStream(file)) {
            all.store(out, "What Pedro Pathing's tuner has measured on this robot");
        }
    }

    static PedroTuning load(File file) throws IOException {
        Properties all = new Properties();
        try (InputStream in = new FileInputStream(file)) {
            all.load(in);
        }
        Map<String, Double> numbers = new LinkedHashMap<>();
        for (String name : all.stringPropertyNames()) numbers.put(name, Double.parseDouble(all.getProperty(name)));
        return new PedroTuning(numbers);
    }
}
