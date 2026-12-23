package io.github.rejatkrishnan.lodestar.sim;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.TagCamera;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.localization.TagSighting;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/**
 * A simulated AprilTag camera with a limited view, a frame rate, late results and noisy measurements,
 * and now and then a completely wrong answer.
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
    private final CameraMount trueMount;
    private CameraMount mount;
    private final Random random;
    private final ArrayDeque<Frame> frames = new ArrayDeque<>();
    private double nextFrame;

    public double focalPixels = 580, halfWidth = 0.50, halfHeight = 0.38; // tangent of half the view
    public double framesPerSecond = 25, delay = 0.055;
    public double cornerPixels = 0.35;
    public double maxRange = 110;

    /** Reports clusters of tags, as the FTC SDK does, and not the tags one by one. */
    public boolean seesClusters;

    /** Chance that a sighting is badly wrong. */
    public double falseRate = 0.01;

    /** @param trueMount where the camera really is, which the robot's code may have slightly wrong */
    public SimCamera(
            MecanumSim sim, SimField field, String name, CameraMount believed, CameraMount trueMount, long seed) {
        this.sim = sim;
        this.field = field;
        this.name = name;
        this.mount = believed;
        this.trueMount = trueMount;
        this.random = new Random(seed);
    }

    /** Where the camera really is, which the robot's code does not know. */
    public CameraMount trueMount() {
        return trueMount;
    }

    /** Takes pictures when it is time. */
    public void advance() {
        double now = sim.seconds();
        if (now < nextFrame) return;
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
            double stretch = 1 + random.nextGaussian() * range * pixel / l.size;
            double la = left / ahead + random.nextGaussian() * pixel * 0.5;
            double ua = up / ahead + random.nextGaussian() * pixel * 0.5;
            ahead *= stretch;
            if (random.nextDouble() < falseRate) {
                ahead *= 0.5 + random.nextDouble();
                la += random.nextGaussian() * 0.15;
            }
            f.tags.add(new TagSighting(now, l, ahead, la * ahead, ua * ahead, mount, focalPixels));
        }
        if (!f.tags.isEmpty()) frames.add(f);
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
    public String name() {
        return name;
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
