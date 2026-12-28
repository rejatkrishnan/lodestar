package io.github.rejatkrishnan.lodestar.sim;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import java.util.List;

/**
 * A simulated robot for a program that runs as on a real one: on threads of its own and in real time, because its code may sleep or look at the
 * clock. Meanwhile, one more thread moves the world with {@link #step}.
 */
public final class LiveWorld {
    /** Inches and degrees between where the robot is and where it thinks it is. No sensor is off by so much before START. */
    private static final double ELSEWHERE = 4;

    /** Nobody waits for the world for more milliseconds than this. A program has to end within a second after STOP, whatever happens. */
    private static final int LONGEST = 100;

    private final SimHardware world;
    private long steps; // that the world has made. Its lock is the world
    private volatile boolean over;

    public LiveWorld(SimHardware world) {
        this.world = world;
    }

    /** What the robot finds when it looks for its hardware. */
    public RobotHardware hardware() {
        return world.shared();
    }

    /** The robot has found its hardware. It gets mechanisms that fit it. */
    public void connected(LodestarRobot robot, boolean driverControl) {
        synchronized (world) {
            world.setUp(robot, driverControl);
        }
    }

    /** Puts the robot where its program begins. From now on, somebody looks after it whenever the program is busy with something else. */
    public void begin(LodestarRobot robot) {
        synchronized (world) {
            world.placeAtItsStart(robot);
        }
        Thread guard = new Thread(() -> {
            try {
                while (robot.goOnAlone(!over)) next();
            } catch (RuntimeException | Error e) { // one that nobody catches would end the whole app of a real robot
                e.printStackTrace();
            }
        }, "Lodestar guard");
        guard.setDaemon(true);
        guard.start();
    }

    /** Call this in each loop before START. The program may still say where the robot is, and people would put a real robot there. */
    public void beforeStart(LodestarRobot robot) {
        if (robot.drive.isLost()) return;
        Pose says = robot.pose();
        synchronized (world) {
            Pose is = world.truePose();
            double turned = Math.toDegrees(Math.abs(Angles.wrap(says.heading - is.heading)));
            if (says.distanceTo(is) > ELSEWHERE || turned > ELSEWHERE) world.placeAtItsStart(robot);
        }
    }

    /** Moves the world by so many seconds. */
    public void step(double seconds) {
        synchronized (world) {
            world.advance(seconds);
            steps++;
            world.notifyAll();
        }
    }

    /** Waits until the world has moved. A real loop takes about as long, because it asks the hubs. */
    public void next() {
        synchronized (world) {
            long before = steps, until = System.nanoTime() + LONGEST * 1000000L;
            try {
                if (over) world.wait(1);
                while (steps == before && !over && until - System.nanoTime() > 0) world.wait(LONGEST);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        }
    }

    /** The program is over. Nobody has to wait any more, and nothing moves the robot. */
    public void end() {
        over = true;
        synchronized (world) {
            world.notifyAll();
        }
    }

    /** What the robot has driven into since the last call, see {@link SimHardware#newHits}. */
    public List<String> newHits(double startedAt) {
        synchronized (world) {
            return world.newHits(startedAt);
        }
    }

    /** What the clock of this world says, in seconds. */
    public double seconds() {
        synchronized (world) {
            return world.sim.seconds();
        }
    }

    /** Where the robot really faces, in degrees. */
    public double heading() {
        synchronized (world) {
            return world.truePose().headingDegrees();
        }
    }
}
