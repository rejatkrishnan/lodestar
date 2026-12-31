package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.mechanism.PositionMotor;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.plan.Traffic;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.season.Hives;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.tuning.AutoTuner;
import java.lang.reflect.Field;
import java.lang.reflect.Proxy;
import java.util.Map;

/** A plain robot for the tests, and a few helpers. */
public class TestRobot extends LodestarRobot {
    private static RobotCalibration tuned, tunedWithOtos;

    public TestRobot(boolean threeWheels, boolean camera) {
        this(threeWheels, camera ? CameraMount.at(7, 0, 9).pitchUp(35) : null);
    }

    public TestRobot(boolean threeWheels, CameraMount camera) {
        motors("fl", "fr", "bl", "br");
        if (threeWheels) threeWheels("left", "right", "strafe", OdometryPod.GOBILDA_4_BAR);
        else pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
        if (camera != null) webcam("camera", camera);
        game(new Biobuzz());
        hideDashboard();
    }

    /** A robot with a SparkFun OTOS. */
    public static final class WithOtos extends LodestarRobot {
        public WithOtos() {
            motors("fl", "fr", "bl", "br");
            otos("sensor_otos");
            game(new Biobuzz());
            hideDashboard();
        }
    }

    /** The simulated robot, posing as a real one. What Robot.java says about the real robot's shape then counts. */
    public static RobotHardware notSimulated(SimHardware hardware) {
        return (RobotHardware) Proxy.newProxyInstance(TestRobot.class.getClassLoader(),
                new Class<?>[] {RobotHardware.class},
                (proxy, method, args) -> method.getName().equals("isSimulated") ? false : method.invoke(hardware, args));
    }

    /** Afterwards nobody remembers where the robot and its mechanisms were, nor its cables, as if the Control Hub had been off. */
    public static void restartApp() {
        WarmUp.startOver();
        try {
            for (String name : new String[] {"remembered", "rememberedTuning"}) {
                Field remembered = Drive.class.getDeclaredField(name);
                remembered.setAccessible(true);
                remembered.set(null, null);
            }
            Field places = PositionMotor.class.getDeclaredField("LAST");
            places.setAccessible(true);
            ((Map<?, ?>) places.get(null)).clear();
            Field leans = Hives.class.getDeclaredField("last");
            leans.setAccessible(true);
            leans.set(null, null);
            Field balls = Traffic.class.getDeclaredField("leftAt");
            balls.setAccessible(true);
            balls.set(null, Double.NEGATIVE_INFINITY);
        } catch (ReflectiveOperationException e) {
            throw new AssertionError(e);
        }
    }

    /** Drives a path to its end. */
    public static double secondsFor(Path path, LodestarRobot robot, SimHardware hardware) {
        hardware.place(path.start());
        robot.connect(hardware);
        while (!robot.loopBeforeStart(true)) hardware.advance(0.010);
        robot.drive.setPose(path.start());
        Command command = robot.drive.follow(path);
        robot.run(command);
        double began = hardware.sim.seconds();
        do {
            robot.loop();
            hardware.advance(0.010);
        } while (robot.scheduler().isRunning(command));
        double seconds = hardware.sim.seconds() - began, off = hardware.truePose().distanceTo(path.end());
        robot.close();
        assertTrue(off + " in from the end of " + path, off < 3);
        return seconds;
    }

    /** Runs the auto-tuner on simulated hardware. */
    public static AutoTuner tune(LodestarRobot robot, SimHardware hardware) {
        robot.connect(hardware);
        AutoTuner tuner = new AutoTuner(robot);
        while (!tuner.step()) hardware.advance(0.010);
        return tuner;
    }

    /** What the auto-tuner finds for the standard simulated robot. */
    public static synchronized RobotCalibration tunedOnce() {
        if (tuned == null) tuned = tune(new TestRobot(false, false), new SimHardware(new SimConfig(), 1)).result();
        return tuned;
    }

    /** The same for one with an OTOS. */
    public static synchronized RobotCalibration tunedWithOtos() {
        if (tunedWithOtos == null) tunedWithOtos = tune(new WithOtos(), new SimHardware(new SimConfig(), 1)).result();
        return tunedWithOtos;
    }
}
