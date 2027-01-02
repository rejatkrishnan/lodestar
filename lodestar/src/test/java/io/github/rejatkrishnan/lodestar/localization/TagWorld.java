package io.github.rejatkrishnan.lodestar.localization;

import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.sim.SimField;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/** A robot that somebody drives around the HIVEs of BIOBUZZ, where its odometry has it, and what a camera on it sees of their tags. */
final class TagWorld {
    private static final double STEP = 0.01, LATE = 0.02, ARRIVES = 0.05, WIDE = 0.39, HIGH = 0.29, FAR = 110;
    private static final int PICTURE = 4; // steps between two of them

    /** Places around the two HIVEs, and how many degrees a camera looks past them from there. */
    private static final double[][] AROUND = {{54, -36, 12}, {45, -8, -14}, {57, 26, 18}, {46, 44, -10}, {58, 6, 5}};

    final SimField field = new SimField(new Biobuzz().tags());
    final PoseEstimator robot = new PoseEstimator(); // it has no idea where it is
    final List<TagSighting> arrived = new ArrayList<>(); // the pictures that have come in since the last step
    CameraMount camera;
    double lens; // everything is further away than the camera says, by this share
    double nonsense; // the share of all tags for which the camera is quite wrong
    boolean isMixedUp; // the odometry takes left for right
    double gyroDrifts; // radians a second
    double speed = 30, turns = 1.2; // how fast somebody drives, in inches and radians a second
    double time;
    Pose at, odometry;

    private final Random random;
    private final List<TagSighting> onTheirWay = new ArrayList<>();
    private final double[] slow = new double[3]; // what the picture gets wrong for a while: how far away, left and up
    private int steps;

    TagWorld(CameraMount camera, Pose at, Random random) {
        this.camera = camera;
        this.at = at;
        this.random = random;
        odometry = new Pose(30 * random.nextGaussian(), 30 * random.nextGaussian(), random.nextGaussian());
        robot.reset(Pose.ZERO, odometry, 0);
        robot.guess();
        tip("RED", true);
        tip("BLUE", false);
    }

    /** One of the two cells of each HIVE is always up. */
    void tip(String alliance, boolean audienceIsUp) {
        field.setPlace(alliance + " AUDIENCE", audienceIsUp ? 0 : 1);
        field.setPlace(alliance + " SCORING", audienceIsUp ? 1 : 0);
    }

    /** Drives there in a straight line, and turns on the way. */
    void driveTo(double x, double y, double heading, Runnable each) {
        double inches = Math.hypot(x - at.x, y - at.y), turn = Angles.wrap(heading - at.heading);
        int count = (int) Math.ceil(Math.max(inches / speed, Math.abs(turn) / turns) / STEP);
        Pose from = at;
        for (int i = 1; i <= count; i++) {
            double share = (double) i / count;
            move(new Pose(from.x + share * (x - from.x), from.y + share * (y - from.y), from.heading + share * turn), each);
        }
    }

    /** Stands for a while. */
    void stand(double seconds, Runnable each) {
        for (double end = time + seconds; time < end; ) move(at, each);
    }

    /** Somebody lifts the robot, and puts it down there. Its gyro sees some of that, and its odometry wheels only roll a little. */
    void carryTo(double x, double y, double heading, Runnable each) {
        Pose from = at;
        for (int i = 1; i <= 150; i++) {
            double share = i / 150.0;
            at = new Pose(from.x + share * (x - from.x), from.y + share * (y - from.y), from.heading + share * (heading - from.heading));
            odometry = new Pose(odometry.x + 0.02, odometry.y - 0.014, odometry.heading + 0.003);
            step(each);
        }
    }

    /** Drives around in front of the HIVEs, so that the camera sees them most of the time. */
    void driveAround(Runnable each) {
        for (double[] to : AROUND) driveTo(to[0], to[1], toward(to[0], to[1], to[2]), each);
    }

    /** How the robot has to stand there, so that its camera looks so many degrees past the middle of the field. */
    double toward(double x, double y, double aside) {
        return Math.atan2(-y, -x) + Math.toRadians(aside - camera.yaw);
    }

    private void move(Pose next, Runnable each) {
        Pose step = next.relativeTo(at);
        double inches = 0.03 * Math.sqrt(Math.hypot(step.x, step.y)), radians = 0.004 * Math.sqrt(Math.abs(step.heading)) + 0.00004;
        odometry = odometry.plusLocal(new Pose(step.x + inches * random.nextGaussian(), (isMixedUp ? -step.y : step.y) + inches * random.nextGaussian(),
                step.heading + radians * random.nextGaussian() + gyroDrifts * STEP));
        at = next;
        step(each);
    }

    private void step(Runnable each) {
        time += STEP;
        robot.odometry(time, odometry);
        if (++steps % PICTURE == 0) takePicture();
        arrived.clear();
        while (!onTheirWay.isEmpty() && onTheirWay.get(0).time - LATE + ARRIVES <= time) arrived.add(onTheirWay.remove(0));
        each.run();
    }

    private void takePicture() {
        double keep = Math.exp(-PICTURE * STEP / 0.4), c = Math.cos(at.heading), s = Math.sin(at.heading);
        for (int i = 0; i < 3; i++) slow[i] = keep * slow[i] + Math.sqrt(1 - keep * keep) * random.nextGaussian();
        double[] seen = new double[3];
        for (TagMap.Landmark l : field.landmarks()) {
            if (!l.key.contains("#")) continue;
            double[] tag = field.place(l);
            double dx = tag[0] - at.x, dy = tag[1] - at.y;
            camera.toCamera(c * dx + s * dy, c * dy - s * dx, tag[2], seen);
            double ahead = seen[0], left = seen[1] / ahead, up = seen[2] / ahead;
            if (ahead < 6 || ahead > FAR || Math.abs(left) > WIDE || Math.abs(up) > HIGH) continue;
            if ((at.x - tag[0]) * Math.signum(tag[0]) < 0.25 * ahead) continue; // nobody can read it from the side or from behind
            ahead *= 1 + 0.005 * random.nextGaussian() + 0.0002 * ahead * slow[0];
            left += 0.001 * random.nextGaussian() + 0.0015 * slow[1];
            up += 0.001 * random.nextGaussian() + 0.0015 * slow[2];
            if (random.nextDouble() < nonsense) ahead *= 0.5 + random.nextDouble();
            onTheirWay.add(new TagSighting(time + LATE, l, ahead / (1 + lens), left * ahead, up * ahead, camera, 600));
        }
    }
}
