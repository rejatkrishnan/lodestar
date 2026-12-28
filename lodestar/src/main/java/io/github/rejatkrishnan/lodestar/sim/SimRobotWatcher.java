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

/** Sees the other robots of the simulator the way {@link FloorScan} does: late, not exactly, and only where the camera sees the floor. */
final class SimRobotWatcher implements RobotWatcher {
    private static final int WIDTH = 160;
    private static final double EVERY = 1 / 20.0, DELAY = 0.08;

    /** In this share of the pictures it doesn't find a robot, for example because of a shadow. */
    private static final double MISSES = 0.1;

    /** Inches between the floor and the frame of the others, and how thick a wall is. */
    private static final double GROUND_CLEARANCE = 1, WALL = 2;

    private final MecanumSim sim;
    private final List<SimRobot> others;
    private final SimCamera camera;
    private final Random random;
    private final ArrayDeque<List<FloorScan.Edge>> pictures = new ArrayDeque<>();
    private final ArrayDeque<Double> times = new ArrayDeque<>();
    private FloorScan view, real; // where the robot takes its camera to be, and where it is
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
            real = view.at(camera.trueMount());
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
            pictures.add(look());
            times.add(now);
        }
        boolean fresh = false;
        while (!times.isEmpty() && times.peek() + DELAY <= now) {
            FloorScan.group(times.poll(), pictures.poll(), field, out);
            fresh = true;
        }
        return fresh;
    }

    /** What is in the picture. A robot can hide another one that is behind it, and two that touch look like one. */
    private List<FloorScan.Edge> look() {
        List<double[]> seen = new ArrayList<>();
        Pose p = sim.truePose();
        CameraMount mount = camera.trueMount();
        double c = Math.cos(p.heading), s = Math.sin(p.heading);
        for (SimRobot o : others) {
            if (random.nextDouble() < MISSES) continue;
            double dx = o.x - p.x, dy = o.y - p.y, ahead = dx * c + dy * s, left = -dx * s + dy * c;
            double range = Math.hypot(ahead - mount.forward, left - mount.left), off = 0.4 + 0.0008 * range * range;
            addRobot(seen, ahead + off * random.nextGaussian(), left + 0.02 * range * random.nextGaussian(), o.heading - p.heading);
        }
        addWalls(seen, p);
        return view().scan(seen, real);
    }

    /** The walls of the field, if there are any. */
    private void addWalls(List<double[]> things, Pose p) {
        double wall = sim.wall() + WALL / 2, c = Math.cos(p.heading), s = Math.sin(p.heading);
        if (Double.isInfinite(wall)) return;
        for (int i = 0; i < 4; i++) {
            double dx = (i == 0 ? wall : i == 1 ? -wall : 0) - p.x, dy = (i == 2 ? wall : i == 3 ? -wall : 0) - p.y;
            double halfX = i < 2 ? WALL / 2 : wall, halfY = i < 2 ? wall : WALL / 2;
            things.add(new double[] {dx * c + dy * s, -dx * s + dy * c, halfX, halfY, -p.heading, 0});
        }
    }

    /** A square frame on four wheels. The camera sees some of the floor under it. */
    private static void addRobot(List<double[]> things, double ahead, double left, double turned) {
        double c = Math.cos(turned), s = Math.sin(turned), half = SimRobot.HALF_SIDE;
        things.add(new double[] {ahead, left, half, half, turned, GROUND_CLEARANCE});
        for (int i = 0; i < 4; i++) {
            double x = (i < 2 ? 1 : -1) * (half - 2.4), y = (i % 2 == 0 ? 1 : -1) * (half - 0.8);
            things.add(new double[] {ahead + x * c - y * s, left + x * s + y * c, 1.2, 0.8, turned, 0});
        }
    }

    @Override
    public boolean notices(double ahead, double left) {
        return view().notices(ahead, left);
    }

    @Override
    public boolean canSee(double ahead, double left) {
        return view().canSee(ahead, left);
    }
}
