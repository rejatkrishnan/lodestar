package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.PlainRobot.Kind;
import io.github.rejatkrishnan.lodestar.PlainRobot.Sees;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.control.PathFollower;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Vec2;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.Random;
import java.util.function.Consumer;

/** A tuned robot with plain wheels that stands somewhere on a simulated field, and drives there for a test. */
public final class PlainTrial {
    public final SimHardware hardware;
    public final PlainRobot robot;

    private final Kind kind;
    private final Random random;
    private Runnable eachLoop = () -> {};

    /** @param large says how large it is, so that it can find ways and turn beside walls */
    public PlainTrial(Kind kind, Sees sees, Pose start, boolean large, int day) {
        this(kind, sees, start, large, day, c -> {});
    }

    /** @param differs what is different today from when it was tuned */
    public PlainTrial(Kind kind, Sees sees, Pose start, boolean large, int day, Consumer<SimConfig> differs) {
        this.kind = kind;
        SimConfig config = PlainRobot.config(kind);
        differs.accept(config);
        random = new Random(day * 7919L + 12345);
        hardware = new SimHardware(config, day);
        hardware.saveCalibration(PlainRobot.tunedOnce(kind, sees));
        hardware.place(start);
        robot = new PlainRobot(kind, sees, large);
        robot.connect(kind == Kind.RUBBER ? TestRobot.notSimulated(hardware) : hardware); // so that what it says about its odometry wheels counts
        while (!robot.loopBeforeStart(true)) hardware.advance(0.010);
        robot.drive.setPose(start);
    }

    /** Does this after every loop. */
    public void eachLoop(Runnable does) {
        eachLoop = does;
    }

    /** One loop, which takes a little longer now and then, as on a real hub. */
    public void loop() {
        robot.loop();
        hardware.advance(0.007 + 0.013 * random.nextDouble());
        eachLoop.run();
    }

    public void loop(double seconds) {
        for (double end = now() + seconds; now() < end;) loop();
    }

    public double now() {
        return hardware.sim.seconds();
    }

    /** Runs a command until it ends. Returns how many seconds that took, and fails if it takes longer than this. */
    public double run(Command command, double most) {
        double began = now();
        robot.run(command);
        do {
            loop();
            if (now() - began > most) throw new AssertionError("takes longer than " + most + " s: " + state());
        } while (robot.scheduler().isRunning(command));
        return now() - began;
    }

    /** Runs a command to its end, and the robot must not have given up. */
    public double arrives(Command command, double most) {
        double seconds = run(command, most);
        assertFalse("gave up: " + state(), robot.drive.follower().gaveUp());
        return seconds;
    }

    public PathFollower follower() {
        return robot.drive.follower();
    }

    /** So many inches from there the point really is that the robot turns around. That is what it can aim for, because its middle swings. */
    public double off(Pose goal) {
        Vec2 is = axle(hardware.truePose()), should = axle(goal);
        return Math.hypot(is.x - should.x, is.y - should.y);
    }

    /** So many degrees it is really turned away from there. */
    public double turned(Pose goal) {
        return Math.abs(hardware.truePose().headingErrorDegrees(goal));
    }

    public Vec2 axle(Pose p) {
        return new Vec2(p.x + kind.axle() * Math.cos(p.heading), p.y + kind.axle() * Math.sin(p.heading));
    }

    /** So many inches its middle really is beside a path. */
    public double beside(Path path) {
        Pose is = hardware.truePose();
        double near = follower().distanceAlongPath(), off = Double.MAX_VALUE;
        for (double s = near - 4; s <= near + 4; s += 0.1) {
            off = Math.min(off, is.distanceTo(path.poseAt(Math.max(0, Math.min(1, s / path.length())))));
        }
        return off;
    }

    public String state() {
        return kind + " at " + hardware.truePose() + ", thinks it is at " + robot.drive.pose() + ", " + robot.problems();
    }

    public void assertAt(Pose goal, double inches, double degrees) {
        assertTrue(off(goal) + " in off, " + state(), off(goal) < inches);
        assertTrue(turned(goal) + " degrees off, " + state(), turned(goal) < degrees);
    }
}
