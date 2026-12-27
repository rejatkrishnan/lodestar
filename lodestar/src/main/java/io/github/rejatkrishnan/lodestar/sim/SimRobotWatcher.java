package io.github.rejatkrishnan.lodestar.sim;

import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.plan.FloorScan;
import io.github.rejatkrishnan.lodestar.plan.RobotSighting;
import io.github.rejatkrishnan.lodestar.plan.RobotWatcher;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/** Sees the other robots of the simulator the way {@link FloorScan} does: late, not exactly, and only where the camera sees the floor. */
final class SimRobotWatcher implements RobotWatcher {
    private static final int WIDTH = 160;
    private static final double EVERY = 1 / 20.0, DELAY = 0.08;

    /** {@link FloorScan#canSee} leaves out the edge of the picture, so what is there counts as so much further away. */
    private static final double INSIDE = 1.2;

    private final MecanumSim sim;
    private final List<SimRobot> others;
    private final SimCamera camera;
    private final Random random;
    private final ArrayDeque<List<RobotSighting>> pictures = new ArrayDeque<>();
    private final ArrayDeque<Double> times = new ArrayDeque<>();
    private FloorScan view;
    private double next;

    SimRobotWatcher(MecanumSim sim, List<SimRobot> others, SimCamera camera, long seed) {
        this.sim = sim;
        this.others = others;
        this.camera = camera;
        this.random = new Random(seed);
    }

    private FloorScan view() {
        CameraMount mount = camera.mount();
        if (view == null || !view.fits(mount)) {
            int height = (int) Math.round(WIDTH * camera.halfHeight / camera.halfWidth);
            view = new FloorScan(WIDTH, height, mount, WIDTH / 2.0 / camera.halfWidth);
        }
        return view;
    }

    @Override
    public boolean sees() {
        return camera.knowsLens() && view().seesFloor();
    }

    @Override
    public boolean collect(List<RobotSighting> out, Field field) {
        double now = sim.seconds();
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
        Pose p = sim.truePose();
        CameraMount mount = camera.trueMount();
        double c = Math.cos(p.heading), s = Math.sin(p.heading);
        for (SimRobot o : others) {
            double dx = o.x - p.x, dy = o.y - p.y;
            double ahead = dx * c + dy * s - mount.forward, left = -dx * s + dy * c - mount.left;
            double range = Math.hypot(ahead, left);
            if (range <= SimRobot.RADIUS + 1 || random.nextDouble() < 0.1) continue;
            // Of a robot that is only partly in the picture, the camera sees that part, and takes its middle for the middle of the robot.
            double yaw = Math.toRadians(mount.yaw), half = Math.asin(SimRobot.RADIUS / range), edge = Math.atan(0.9 * camera.halfWidth);
            double direction = Angles.wrap(Math.atan2(left, ahead) - yaw);
            double from = Math.max(-edge, direction - half), to = Math.min(edge, direction + half), seenTo = (from + to) / 2;
            if (to - from < Math.min(0.12, half)) continue;
            double aside = range * Math.sin(seenTo - direction);
            double near = range * Math.cos(seenTo - direction) - Math.sqrt(Math.max(0, SimRobot.RADIUS * SimRobot.RADIUS - aside * aside));
            double a = near * Math.cos(seenTo + yaw), l = near * Math.sin(seenTo + yaw), nearest = view().nearest();
            // Of a robot that is so near that its bottom is below the picture, the camera sees the upper part. It looks as if it stood where
            // the picture begins.
            double away = Math.max(1, Math.hypot(a, l)), seenAt = Math.max(1, nearest / away), inside = Math.max(1, INSIDE * nearest / away);
            if (!view().canSee(mount.forward + a * inside, mount.left + l * inside)) continue;
            a = mount.forward + a * seenAt;
            l = mount.left + l * seenAt;
            double off = range * range * 0.0008 + 0.4;
            boolean onLeft = direction + half > edge, onRight = direction - half < -edge;
            seen.add(new RobotSighting(now, a + off * random.nextGaussian(), l + 0.02 * range * random.nextGaussian(), range * (to - from), seenAt > 1,
                    onLeft, onRight));
        }
        return seen;
    }

    @Override
    public boolean canSee(double ahead, double left) {
        return view().canSee(ahead, left);
    }
}
