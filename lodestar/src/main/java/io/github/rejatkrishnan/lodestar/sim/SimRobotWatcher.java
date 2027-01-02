package io.github.rejatkrishnan.lodestar.sim;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.plan.BallPicture;
import io.github.rejatkrishnan.lodestar.plan.CameraTilt;
import io.github.rejatkrishnan.lodestar.plan.FloorScan;
import io.github.rejatkrishnan.lodestar.plan.FloorWatcher;
import io.github.rejatkrishnan.lodestar.plan.RobotSighting;
import io.github.rejatkrishnan.lodestar.plan.RobotWatcher;
import io.github.rejatkrishnan.lodestar.plan.Solid;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/** Sees the other robots of the simulator the way {@link FloorScan} does: late, not exactly, and only where the camera sees the floor. */
final class SimRobotWatcher implements RobotWatcher {
    private static final int WIDTH = 160;
    private static final double EVERY = 1 / 20.0, DELAY = 0.08;

    /** In this share of the pictures it doesn't find a robot, for example because of a shadow. The second number is for a ball. */
    private static final double MISSES = 0.1, MISSES_BALLS = 0.04;

    /** Inches between the floor and the frame of the others, and how thick a wall is. */
    private static final double GROUND_CLEARANCE = 1, WALL = 2;

    private final MecanumSim sim;
    private final List<SimRobot> others;
    private final SimCamera camera;
    private final Random random;
    private final FloorWatcher floor;
    private final ArrayDeque<Picture> pictures = new ArrayDeque<>();
    private FloorScan real; // how the camera really sits, wherever the robot takes it to be
    private CameraMount sits; // in the same way
    private double next;

    /** What was in front of the camera at some time, and where the robot was then. */
    private static final class Picture {
        final double time;
        final Pose robot;
        final List<Solid> things;

        Picture(double time, Pose robot, List<Solid> things) {
            this.time = time;
            this.robot = robot;
            this.things = things;
        }
    }

    SimRobotWatcher(MecanumSim sim, List<SimRobot> others, SimCamera camera, long seed) {
        this.sim = sim;
        this.others = others;
        this.camera = camera;
        this.random = new Random(seed);
        floor = new FloorWatcher(new CameraTilt(camera.mount()), camera::mount);
    }

    /** The camera comes up when somebody asks for it the first time. */
    private FloorWatcher floor() {
        if (sits == camera.trueMount()) return floor;
        int height = (int) Math.round(WIDTH * camera.halfHeight / camera.halfWidth);
        double focal = WIDTH / 2.0 / camera.halfWidth;
        if (sits == null) floor.begin(WIDTH, height, focal);
        sits = camera.trueMount();
        real = new FloorScan(WIDTH, height, sits, focal);
        return floor;
    }

    @Override
    public boolean sees() {
        return camera.knowsLens() && floor().sees();
    }

    @Override
    public boolean collect(List<RobotSighting> out, Field field) {
        double now = sim.seconds();
        if (now >= next) {
            next = now + EVERY;
            if (camera.sends) pictures.add(new Picture(now, sim.truePose(), things()));
        }
        boolean isNew = false;
        while (!pictures.isEmpty() && pictures.peek().time + DELAY <= now) {
            Picture p = pictures.poll();
            if (floor().next() == null) continue;
            floor.take(p.time, p.things, p.robot, real);
            isNew |= floor.collect(out, field);
        }
        return isNew;
    }

    @Override
    public BallPicture balls() {
        return floor.balls();
    }

    @Override
    public void matchStarted() {
        floor.matchStarted();
    }

    @Override
    public String problem() {
        return floor.problem();
    }

    /** Everything that may be in the picture now. */
    private List<Solid> things() {
        List<Solid> seen = new ArrayList<>(sim.solids());
        List<Solid> balls = new ArrayList<>(camera.balls);
        if (camera.loose != null) camera.loose.addTo(balls);
        for (Solid b : balls) if (random.nextDouble() >= MISSES_BALLS) seen.add(b);
        Pose p = sim.truePose();
        CameraMount mount = camera.trueMount();
        double c = Math.cos(p.heading), s = Math.sin(p.heading), lensX = p.x + mount.forward * c - mount.left * s;
        double lensY = p.y + mount.forward * s + mount.left * c;
        for (SimRobot o : others) {
            if (random.nextDouble() < MISSES) continue;
            double range = Math.hypot(o.x - lensX, o.y - lensY), ahead = (0.4 + 0.0008 * range * range) * random.nextGaussian();
            double left = 0.02 * range * random.nextGaussian();
            addRobot(seen, new Pose(o.x + ahead * c - left * s, o.y + ahead * s + left * c, o.heading));
        }
        addWalls(seen);
        return seen;
    }

    /** The walls of the field, if there are any. */
    private void addWalls(List<Solid> things) {
        double middle = sim.wall() + WALL / 2;
        if (Double.isInfinite(middle)) return;
        for (int side = -1; side <= 1; side += 2) {
            things.add(Solid.box("wall", side * middle, 0, WALL, 2 * middle));
            things.add(Solid.box("wall", 0, side * middle, 2 * middle, WALL));
        }
    }

    /** A square frame on four wheels. The camera sees some of the floor under it. */
    private static void addRobot(List<Solid> things, Pose at) {
        double side = 2 * SimRobot.HALF_SIDE;
        things.add(Solid.box("robot", at, side, side).between(GROUND_CLEARANCE, Double.POSITIVE_INFINITY));
        for (int i = 0; i < 4; i++) {
            Pose wheel = at.plusLocal(new Pose((i < 2 ? 1 : -1) * (side / 2 - 2.4), (i % 2 == 0 ? 1 : -1) * (side / 2 - 0.8), 0));
            things.add(Solid.box("wheel", wheel, 2.4, 1.6));
        }
    }

    @Override
    public boolean notices(double ahead, double left) {
        return floor().notices(ahead, left);
    }

    @Override
    public boolean canSee(double ahead, double left) {
        return floor().canSee(ahead, left);
    }
}
