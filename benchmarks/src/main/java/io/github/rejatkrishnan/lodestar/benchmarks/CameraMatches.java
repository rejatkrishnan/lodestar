package io.github.rejatkrishnan.lodestar.benchmarks;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimField;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Random;
import java.util.stream.Collectors;
import java.util.stream.IntStream;

/**
 * Whole matches in which the robot drives by what its camera and its odometry say. How far from its goal does it stop?
 *
 * <p>Somebody puts the robot down a quarter of an inch and half a degree off. It drives an autonomous between a launching spot and
 * the loading zone, and then to places all over the field, for two and a half minutes. The HIVEs tip over now and then, never
 * hang exactly where the drawing says, and don't come to rest in exactly the same place twice. The camera was measured with a
 * ruler. Its lens bends, and its pictures are blurred, late and sometimes wrong.
 *
 * <p>Run it with {@code ./gradlew -p benchmarks cameraMatches}.
 */
public final class CameraMatches {
    private static final int MATCHES = 80;
    private static final double SECONDS = 150;

    /** How exactly a team puts its robot down: inches each way, and degrees. */
    private static final double PLACED = 0.25, TURNED = 0.5;

    /** How far a HIVE hangs from its place in the drawing, and how much that changes each time it tips, in inches each way. */
    private static final double HANGS_OFF = 0.5, RESTS_OFF = 0.2;

    /** Places the robot drives to after its autonomous. It goes near them, not exactly to them. */
    private static final double[][] PLACES = {
        {44, -12.75, 180}, {-44, -12.75, 0}, {-35, -57, -90}, {55, -30, 150}, {-55, 20, -20}, {30, 50, -120},
        {-30, 48, -60}, {48, 14, 180}, {-48, 12, 0}, {10, -50, 90}, {-20, -48, 60}
    };

    private static final class Robot extends LodestarRobot {
        Robot(String camera) {
            motors("fl", "fr", "bl", "br");
            pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
            CameraMount mount = CameraMount.at(7, 0, 9).pitchUp(38);
            if (camera.equals("webcam")) webcam("camera", mount);
            if (camera.equals("Limelight")) limelight("camera", mount);
            game(new Biobuzz());
            hideDashboard();
        }
    }

    public static void main(String[] args) {
        Locale.setDefault(Locale.US);
        System.out.println("The robot:");
        RobotCalibration calibration = new LodestarDriver(World.workshop(false)).calibration;
        System.out.printf("%nInches from its goal when the robot stops, in %d matches%n", MATCHES);
        System.out.printf("%-40s %8s %8s %8s %8s%n", "", "stops", "half", "95%", "worst");
        for (boolean hits : new boolean[] {false, true}) {
            for (String camera : new String[] {"webcam", "Limelight", "no camera"}) {
                List<Double> misses = IntStream.range(0, MATCHES).parallel()
                        .mapToObj(day -> new CameraMatches(day).play(calibration, camera, hits))
                        .flatMap(List::stream).sorted().collect(Collectors.toList());
                System.out.printf("%-40s %8d %8.2f %8.2f %8.2f%n", camera + (hits ? ", hit by other robots" : ""), misses.size(),
                        misses.get(misses.size() / 2), misses.get(misses.size() * 95 / 100), misses.get(misses.size() - 1));
            }
        }
    }

    private final Random random;
    private final SimHardware hardware;
    private final Hives hives;

    private CameraMatches(int day) {
        random = new Random(day * 7919L + 13);
        hardware = new SimHardware(new SimConfig(), 1000 + day);
        hives = new Hives(new Random(day + 5));
    }

    /** Plays one match, and says how far from its goal the robot was each time it stopped. */
    private List<Double> play(RobotCalibration calibration, String camera, boolean hits) {
        hardware.pods.scaleError = 0.002 * random.nextGaussian();
        hardware.pods.gyroScale = 0.0008 * random.nextGaussian();
        hardware.pods.gyroDrift = 0.0001 * random.nextGaussian();
        hardware.pods.slip = 0.006;
        hardware.saveCalibration(calibration);
        Pose start = Pose.of(61.6, -12.75, 180);
        hardware.place(new Pose(start.x + PLACED * random.nextGaussian(), start.y + PLACED * random.nextGaussian(),
                start.heading + Math.toRadians(TURNED) * random.nextGaussian()));
        Robot robot = new Robot(camera);
        robot.connect(hardware);
        robot.drive.setPose(start);

        List<Path> autonomous = autonomous(start);
        List<Double> misses = new ArrayList<>();
        double loop = between(0.008, 0.016), nextHit = 15, redTips = between(9, 13), blueTips = between(14, 22), restsUntil = 0;
        boolean red = false, blue = false;
        hives.lean(hardware.field, red, blue);
        Command drive = null;
        Pose goal = start;
        while (true) {
            double t = hardware.sim.seconds();
            if (t > SECONDS) break;
            if (drive != null && !robot.scheduler().isRunning(drive)) {
                drive = null;
                misses.add(hardware.sim.truePose().distanceTo(goal));
                restsUntil = t + between(0.3, 1.8);
            }
            if (drive == null && t >= restsUntil) {
                if (autonomous.isEmpty()) {
                    double[] near = PLACES[random.nextInt(PLACES.length)];
                    goal = Pose.of(near[0] + 6 * random.nextGaussian(), near[1] + 6 * random.nextGaussian(),
                            near[2] + 12 * random.nextGaussian());
                    drive = robot.drive.goTo(goal);
                } else {
                    Path path = autonomous.remove(0);
                    goal = path.end();
                    drive = robot.drive.follow(path);
                }
                robot.run(drive);
            }
            if (hits && t > nextHit) {
                nextHit = t + between(20, 30);
                Pose p = hardware.sim.truePose();
                double way = between(0, 2 * Math.PI), far = between(2, 5);
                hardware.place(new Pose(p.x + far * Math.cos(way), p.y + far * Math.sin(way), p.heading));
            }
            if (t > redTips) {
                red = !red;
                redTips = t + between(25, 55);
                hives.lean(hardware.field, red, blue);
            }
            if (t > blueTips) {
                blue = !blue;
                blueTips = t + between(25, 55);
                hives.lean(hardware.field, red, blue);
            }
            robot.loop();
            hardware.advance(loop * between(0.85, 1.25));
        }
        robot.close();
        return misses;
    }

    private static List<Path> autonomous(Pose start) {
        Pose near = Pose.of(44, -12.75, 180), loading = Pose.of(-35, -57, -90), far = Pose.of(-44, -12.75, 0);
        List<Path> paths = new ArrayList<>();
        paths.add(Path.from(start).lineTo(near).build());
        paths.add(Path.from(near).curveTo(30, -46, 8, -46).turnTo(-90).lineTo(-16, -46)
                .curveTo(-35, -46, loading.x, loading.y).build());
        paths.add(Path.from(loading).curveTo(-44, -36, far.x, far.y).turnTo(0).build());
        paths.add(Path.from(far).curveTo(-44, -36, loading.x, loading.y).turnTo(-90).build());
        paths.add(Path.from(loading).curveTo(-44, -36, far.x, far.y).turnTo(0).build());
        return paths;
    }

    private double between(double low, double high) {
        return low + (high - low) * random.nextDouble();
    }

    /** Where the four openings of the two HIVEs really hang, in each of the two ways a HIVE can lean. */
    private static final class Hives {
        private static final String[] OPENINGS = {"RED SCORING", "RED AUDIENCE", "BLUE AUDIENCE", "BLUE SCORING"};
        private static final int[] FIRST_TAG = {30, 34, 38, 42};

        private final Random random;
        private final double[][][] off = new double[OPENINGS.length][2][3];
        private boolean red, blue;

        Hives(Random random) {
            this.random = random;
            for (double[][] opening : off) for (double[] place : opening) move(place, HANGS_OFF);
        }

        private void move(double[] place, double inches) {
            for (int i = 0; i < 3; i++) place[i] += inches * random.nextGaussian();
        }

        void lean(SimField field, boolean redTipped, boolean blueTipped) {
            if (field == null) return; // no camera looks at it
            for (int i = 0; i < OPENINGS.length; i++) {
                boolean moved = i < 2 ? redTipped != red : blueTipped != blue;
                if (moved) for (double[] place : off[i]) move(place, RESTS_OFF);
            }
            red = redTipped;
            blue = blueTipped;
            Biobuzz.lean(field, red, blue);
            for (int i = 0; i < OPENINGS.length; i++) {
                boolean up = i == 0 ? red : i == 1 ? !red : i == 2 ? blue : !blue;
                double[] o = off[i][up ? 0 : 1];
                field.shift(OPENINGS[i], o[0], o[1], o[2]);
                for (int tag = 0; tag < 4; tag++) field.shift(Integer.toString(FIRST_TAG[i] + tag), o[0], o[1], o[2]);
            }
        }
    }
}
