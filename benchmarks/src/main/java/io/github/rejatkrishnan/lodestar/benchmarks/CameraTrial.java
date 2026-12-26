package io.github.rejatkrishnan.lodestar.benchmarks;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.sim.SimCamera;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/**
 * Does the camera really put the robot right? A robot with worn odometry drives back and forth between the
 * loading zone and the launching spot. After 15 seconds it is lifted {@link #MISSED} inches to the side, which its
 * wheels do not notice, and after 20 seconds the red HIVE tips over and takes its AprilTags with it.
 *
 * <p>Somebody puts the robot down by hand, a quarter of an inch and half a degree off. Nobody has calibrated the camera. Its place
 * comes from a ruler, its angles are off by two degrees, its lens bends and its pictures are stamped late. The HIVEs do not hang
 * exactly where the drawing says.
 */
final class CameraTrial {
    static final double MISSED = 3.7, HIT_AT = 15, TIPS_AT = 20, SECONDS = 32;

    private static final class Robot extends LodestarRobot {
        Robot(boolean camera) {
            motors("fl", "fr", "bl", "br");
            pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            if (camera) webcam("camera", CameraMount.at(7, 0, 9).pitchUp(35));
            game(new Biobuzz());
            hideDashboard();
        }
    }

    private CameraTrial() {}

    /** Average distance between where the robot is and where it thinks it is, every tenth of a second. */
    static List<double[]> average(RobotCalibration calibration, boolean camera, int days) {
        double[] sum = new double[(int) (SECONDS * 10)];
        for (int day = 0; day < days; day++) {
            double[] one = drive(calibration, camera, 300 + day);
            for (int i = 0; i < sum.length; i++) sum[i] += one[i] / days;
        }
        List<double[]> points = new ArrayList<>();
        for (int i = 0; i < sum.length; i++) points.add(new double[] {i / 10.0, sum[i]});
        return points;
    }

    private static double[] drive(RobotCalibration calibration, boolean camera, long day) {
        SimHardware h = new SimHardware(new SimConfig(), day);
        h.pods.slip = 0.02;
        h.pods.gyroDrift = 0.0004;
        h.pods.scaleError = 0.004;
        h.mountError = 0.5; // inches, which is what a ruler can do
        h.mountAngleError = 2; // degrees
        h.saveCalibration(calibration);
        Path there = Path.from(-44, -12.75, 0).curveTo(-44, -36, -35, -57).turnTo(-90).build();
        Path back = Path.from(there.end()).curveTo(-44, -36, -44, -12.75).turnTo(0).build();
        Random random = new Random(day);
        Pose start = there.start();
        h.place(new Pose(start.x + 0.25 * random.nextGaussian(), start.y + 0.25 * random.nextGaussian(),
                start.heading + Math.toRadians(0.5) * random.nextGaussian()));
        Robot robot = new Robot(camera);
        robot.connect(h);
        for (SimCamera c : h.cameras()) c.falseRate = 0.01;
        if (h.field != null) {
            Biobuzz.lean(h.field, false, false);
            for (String cell : new String[] {"RED SCORING", "RED AUDIENCE", "BLUE SCORING", "BLUE AUDIENCE"}) {
                h.field.shift(cell, 0.5 * random.nextGaussian(), 0.5 * random.nextGaussian(), 0.5 * random.nextGaussian());
            }
        }
        robot.drive.setPose(start);
        double[] error = new double[(int) (SECONDS * 10)];
        boolean hit = false, tipped = false, out = false;
        double nextPath = 0;
        while (h.sim.seconds() < SECONDS) {
            double t = h.sim.seconds();
            if (t >= nextPath) {
                out = !out;
                robot.run(robot.drive.follow(out ? there : back));
                nextPath = t + 2.6;
            }
            if (!hit && t > HIT_AT) {
                hit = true;
                Pose p = h.sim.truePose();
                h.place(new Pose(p.x + MISSED * 0.82, p.y - MISSED * 0.57, p.heading));
            }
            if (!tipped && t > TIPS_AT && h.field != null) {
                tipped = true;
                Biobuzz.lean(h.field, true, false);
            }
            robot.loop();
            int slot = (int) (t * 10);
            if (slot < error.length) error[slot] = robot.pose().distanceTo(h.sim.truePose());
            h.advance(0.012);
        }
        for (int i = 1; i < error.length; i++) if (error[i] == 0) error[i] = error[i - 1];
        robot.close();
        return error;
    }
}
