package io.github.rejatkrishnan.lodestar.sim;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.plan.FloorScan;
import io.github.rejatkrishnan.lodestar.plan.RobotSighting;
import io.github.rejatkrishnan.lodestar.plan.RobotWatcher;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/** Sees {@link SimHardware#others} the way {@link FloorScan} does: late, not exactly, and only in front of the camera. */
final class SimRobotWatcher implements RobotWatcher {
    private static final double EVERY = 1 / 20.0, DELAY = 0.08;

    private final SimHardware world;
    private final CameraMount mount;
    private final FloorScan view;
    private final Random random;
    private final ArrayDeque<List<RobotSighting>> pictures = new ArrayDeque<>();
    private final ArrayDeque<Double> times = new ArrayDeque<>();
    private double next;

    SimRobotWatcher(SimHardware world, CameraMount mount, double viewDegrees, long seed) {
        this.world = world;
        this.mount = mount;
        this.view = new FloorScan(160, 90, mount, 80 / Math.tan(Math.toRadians(viewDegrees / 2)));
        this.random = new Random(seed);
    }

    @Override
    public boolean collect(List<RobotSighting> out, Field field) {
        double now = world.sim.seconds();
        if (now >= next) {
            next = now + EVERY;
            pictures.add(look(now));
            times.add(now);
        }
        boolean fresh = false;
        while (!times.isEmpty() && times.peek() + DELAY <= now) {
            times.poll();
            for (RobotSighting s : pictures.poll()) if (!field.contains(s.time, s.ahead, s.left)) out.add(s);
            fresh = true;
        }
        return fresh;
    }

    private List<RobotSighting> look(double now) {
        List<RobotSighting> seen = new ArrayList<>();
        Pose p = world.sim.truePose();
        double c = Math.cos(p.heading), s = Math.sin(p.heading);
        for (SimRobot o : world.others) {
            double dx = o.x - p.x, dy = o.y - p.y;
            double ahead = dx * c + dy * s - mount.forward, left = -dx * s + dy * c - mount.left;
            double range = Math.hypot(ahead, left), near = (range - SimRobot.RADIUS) / Math.max(1, range);
            double a = mount.forward + ahead * near, l = mount.left + left * near;
            if (near <= 0 || !view.canSee(a, l) || random.nextDouble() < 0.1) continue;
            double off = range * range * 0.0008 + 0.4;
            seen.add(new RobotSighting(now, a + off * random.nextGaussian(), l + 0.02 * range * random.nextGaussian(), 14));
        }
        return seen;
    }

    @Override
    public boolean canSee(double ahead, double left) {
        return view.canSee(ahead, left);
    }
}
