package io.github.rejatkrishnan.lodestar.sim;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.TagCamera;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.localization.TagSighting;
import io.github.rejatkrishnan.lodestar.plan.RobotWatcher;
import io.github.rejatkrishnan.lodestar.plan.Solid;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Random;

/**
 * A simulated AprilTag camera with a limited view, a frame rate, late results and noisy measurements,
 * and now and then a completely wrong answer. Like a real one it also gets some things wrong in every picture: its lens is
 * not quite like its data sheet says, and its pictures are older than they claim.
 */
public final class SimCamera implements TagCamera {
    private static final class Frame {
        final double ready;
        final List<TagSighting> tags = new ArrayList<>();

        Frame(double ready) {
            this.ready = ready;
        }
    }

    private final MecanumSim sim;
    private final SimField field;
    private final String name;
    private CameraMount trueMount;
    private CameraMount mount;
    private final Random random;
    private final ArrayDeque<Frame> frames = new ArrayDeque<>();
    private final ArrayDeque<Double> coming = new ArrayDeque<>(); // when the pictures that are on their way will be there
    private final Map<String, double[]> slow = new HashMap<>(); // for each group of tags: its three errors, and since when
    private double nextFrame, lastPicture = Double.NEGATIVE_INFINITY;

    public double focalPixels = 580, halfWidth = 0.50, halfHeight = 0.38; // tangent of half the view
    public double framesPerSecond = 25, delay = 0.055;
    public double cornerPixels = 0.35;
    public double maxRange = 110;

    /** Reports clusters of tags, as the FTC SDK does, and not the tags one by one. */
    public boolean seesClusters;

    /** Chance that a sighting is badly wrong. */
    public double falseRate = 0.01;

    /**
     * How much nearer everything looks than it is, because the lens is not the one it is taken for, how much its picture is still
     * bent, and how late it stamps a picture.
     */
    public double nearer, bend, late;

    /** By how much the tags are too small, as a share, such as one that was not printed at full size. That makes them look far away. */
    public double tooSmall;

    /** The other robots on the field, and the balls. */
    List<SimRobot> others = new ArrayList<>();
    List<Solid> balls = new ArrayList<>();
    SimBalls loose; // or null

    private SimRobotWatcher robots;
    private final long seed;

    /** False while its cable is loose. */
    public boolean sends = true;

    /** False for a webcam that the FTC SDK has no lens data for. */
    public boolean knowsLens = true;

    /** The size of errors that stay for the better part of a second, from light, blur and the way tags look from there. */
    public double slowly = 1;

    /** @param trueMount where the camera really is, which the robot's code may have slightly wrong */
    public SimCamera(
            MecanumSim sim, SimField field, String name, CameraMount believed, CameraMount trueMount, long seed) {
        this.sim = sim;
        this.field = field;
        this.name = name;
        this.mount = believed;
        this.trueMount = trueMount;
        this.random = new Random(seed);
        this.seed = seed;
    }

    /** Where the camera really is, which the robot's code does not know. */
    public CameraMount trueMount() {
        return trueMount;
    }

    /** Something hits the camera or its holder. From now on it sits here, and nobody tells the robot. */
    public void bump(CameraMount to) {
        trueMount = to;
    }

    /** Takes pictures when it is time. */
    public void advance() {
        double now = sim.seconds();
        if (now < nextFrame || !sends) return;
        nextFrame = Math.max(nextFrame + 1 / framesPerSecond, now);
        Frame f = new Frame(now + delay * (0.9 + 0.2 * random.nextDouble()));
        Pose p = sim.truePose();
        double c = Math.cos(p.heading), s = Math.sin(p.heading);
        double[] seen = new double[3];
        for (TagMap.Landmark l : field.landmarks()) {
            if (l.key.contains("#") != seesClusters) continue;
            double[] at = field.place(l);
            double gx = at[0] - p.x, gy = at[1] - p.y;
            trueMount.toCamera(gx * c + gy * s, -gx * s + gy * c, at[2], seen);
            double ahead = seen[0], left = seen[1], up = seen[2];
            if (ahead < 6 || Math.abs(left / ahead) > halfWidth || Math.abs(up / ahead) > halfHeight) continue;
            double range = Math.sqrt(ahead * ahead + left * left + up * up);
            if (range > maxRange * Math.min(1, l.size / 6) || !field.facing(l, p.x + c * trueMount.forward,
                    p.y + s * trueMount.forward)) {
                continue;
            }
            double pixel = cornerPixels / focalPixels;
            double[] stays = slowErrors(l.key, now);
            double stretch = 1 + random.nextGaussian() * range * pixel / l.size + stays[0] * 0.00024 * range;
            double la = left / ahead, ua = up / ahead, bent = 1 + bend * (la * la + ua * ua);
            la = la * bent + random.nextGaussian() * pixel * 0.5 + stays[1] * 0.0015;
            ua = ua * bent + random.nextGaussian() * pixel * 0.5 + stays[2] * 0.0015;
            ahead *= stretch / (1 - tooSmall);
            if (random.nextDouble() < falseRate) {
                ahead *= 0.5 + random.nextDouble();
                la += random.nextGaussian() * 0.15;
            }
            f.tags.add(new TagSighting(now + late, l, ahead / (1 + nearer), la * ahead, ua * ahead, mount, focalPixels));
        }
        if (!f.tags.isEmpty()) frames.add(f);
        lastPicture(); // so that these don't pile up if nobody ever asks
        coming.add(f.ready);
    }

    private double[] slowErrors(String key, double now) {
        double[] e = slow.computeIfAbsent(key.split("#")[0], k -> new double[] {0, 0, 0, -10});
        if (now == e[3]) return e;
        double keep = Math.exp((e[3] - now) / 0.4);
        for (int i = 0; i < 3; i++) e[i] = keep * e[i] + Math.sqrt(1 - keep * keep) * slowly * random.nextGaussian();
        e[3] = now;
        return e;
    }

    @Override
    public void collect(TagMap map, List<TagSighting> out) {
        while (!frames.isEmpty() && frames.peek().ready <= sim.seconds()) {
            for (TagSighting t : frames.poll().tags) {
                out.add(new TagSighting(t.time, t.landmark, t.ahead, t.left, t.up, mount, t.focalPixels));
            }
        }
    }

    @Override
    public double lastPicture() {
        while (!coming.isEmpty() && coming.peek() <= sim.seconds()) lastPicture = coming.poll();
        return lastPicture;
    }

    /** A Limelight only sends what it has found, and no pictures. */
    @Override
    public RobotWatcher robots() {
        if (robots == null && seesClusters) robots = new SimRobotWatcher(sim, others, this, seed + 77);
        return robots;
    }

    @Override
    public String name() {
        return name;
    }

    @Override
    public boolean knowsLens() {
        return knowsLens;
    }

    @Override
    public CameraMount mount() {
        return mount;
    }

    @Override
    public void setMount(CameraMount newMount) {
        mount = newMount;
    }
}
