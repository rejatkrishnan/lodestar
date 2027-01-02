package io.github.rejatkrishnan.lodestar;

import static io.github.rejatkrishnan.lodestar.command.Commands.sequence;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.Logs;
import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.mechanism.Flywheel;
import io.github.rejatkrishnan.lodestar.mechanism.PositionMotor;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.Collections;
import java.util.List;

/**
 * Makes the first seconds of a match as quick as all later ones.
 *
 * <p>Android runs new code slowly, and only translates what has run thousands of times. A robot is switched on right before its match, so
 * without this its autonomous would have the slowest loops of all. That is why a simulated robot drives {@value #PROGRAMS} very short
 * programs in the background, from the moment when the robot has been switched on, and whenever no program runs. It has a world of its own,
 * and nothing that it does is kept.
 */
public final class WarmUp {
    /** After so many programs, nothing gets any quicker. */
    static final int PROGRAMS = 200;

    /** Each of them is about its first second, because later loops do the same over and over. */
    private static final int LOOPS = 100, BEFORE_START = 20;
    private static final double LOOP_SECONDS = 0.010;

    private static final RobotCalibration TUNED = RobotCalibration.usual(), PLAIN = RobotCalibration.usual(true);

    static final Pose START = Pose.of(44, -12.75, 180);

    /** Any robot will do. This one has what most of the code is about. */
    static final class Stand extends LodestarRobot {
        final PositionMotor lift = add(PositionMotor.lift("lift").ticksPerUnit(100).limits(0, 20));
        final Flywheel launcher = add(new Flywheel("launcher").ticksPerTurn(28));

        Stand(boolean plain) {
            if (plain) tank("frontLeft", "frontRight", "backLeft", "backRight");
            else motors("frontLeft", "frontRight", "backLeft", "backRight");
            twoWheels("forward", "strafe", OdometryPod.GOBILDA_4_BAR);
            practices = true;
            hideDashboard();
        }
    }

    /** It writes its log like the real one, and then throws it away. */
    private static final Logs NOWHERE = new Logs() {
        @Override
        public void save(String kind, String opMode, Table table) {}

        @Override
        public int rows() {
            return BEFORE_START + LOOPS;
        }

        @Override
        public List<String> names() {
            return Collections.emptyList();
        }

        @Override
        public String read(String name) {
            return null;
        }
    };

    private static int done; // programs since the app has started
    private static WarmUp now;
    private static boolean wanted; // false from START to STOP
    private static volatile boolean plain; // the robot of this team has plain wheels, and they drive in another way

    private volatile boolean over;

    WarmUp() {}

    /** Begins, or goes on where it was last interrupted, unless it does that already. Call this while no program is between START and STOP. */
    public static synchronized void begin() {
        wanted = true;
        if (done >= PROGRAMS || now != null && !now.over) return;
        now = new WarmUp();
        Thread thread = new Thread(now::run, "Lodestar warm-up");
        thread.setDaemon(true);
        thread.setPriority(Thread.MIN_PRIORITY);
        thread.start();
    }

    /**
     * Stops within one loop. Call this when START is pressed, because then the robot needs the whole processor. But the very first program goes
     * on to its end, because that is when the app loads everything that driving takes, see {@link #isLoading}.
     */
    public static synchronized void end() {
        wanted = false;
        if (now != null && done > 0) now.over = true;
    }

    /** Tells which wheels the team's robot has. It practices with the same kind. */
    public static void withPlainWheels(boolean has) {
        plain = has;
    }

    /** True while the app still loads what driving takes. A robot that drives meanwhile would have to wait in the middle of it, over and over. */
    public static synchronized boolean isLoading() {
        return now != null && !now.over && done == 0;
    }

    /** As if the app had just started. For tests. */
    static synchronized void startOver() {
        if (now != null) now.over = true;
        now = null;
        done = 0;
        plain = false;
    }

    /** As if the app loaded something that takes very long, until {@link #startOver}. For tests. */
    static synchronized void loadsForever() {
        startOver();
        now = new WarmUp();
    }

    /** How much of it is done, from 0 to 1. */
    public static double share() {
        return (double) programs() / PROGRAMS;
    }

    private static synchronized int programs() {
        return done;
    }

    private void run() {
        try {
            int next = programs();
            while (!over) {
                drive(next);
                synchronized (WarmUp.class) {
                    if (over) return;
                    next = ++done;
                    over = !wanted || done >= PROGRAMS;
                }
            }
        } catch (RuntimeException | Error e) { // anything that nobody catches would end the whole app
            over = true; // then the first seconds are a little slower, and nothing else
        }
    }

    /** One program: from INIT to a second after START. */
    Stand drive(int number) {
        boolean plainWheels = plain;
        Stand robot = new Stand(plainWheels);
        SimHardware world = new SimHardware(SimConfig.typical(robot), number);
        world.saveCalibration(plainWheels ? PLAIN : TUNED);
        world.place(START);
        world.logs = NOWHERE;
        world.remembers = false;
        world.expansionHub.plugIn("frontLeft", "frontRight", "backLeft", "backRight");
        robot.connect(world);
        world.matchMechanisms(robot);
        for (int i = 0; i < BEFORE_START && !over; i++) {
            robot.loopBeforeStart(true);
            world.advance(LOOP_SECONDS);
        }
        robot.drive.setPose(START);
        robot.started(true);
        robot.run(robot.lift.to(8));
        robot.run(robot.launcher.spin(3000));
        robot.run(moves(robot, number));
        for (int i = 0; i < LOOPS && !over; i++) {
            robot.loop();
            world.advance(LOOP_SECONDS);
        }
        robot.close();
        return robot;
    }

    /** A short path and then a way around the HIVE, or back. Every third time, a driver has the sticks. */
    private static Command moves(Stand robot, int number) {
        if (number % 3 == 2) return robot.drive.sticks(() -> 0.7, () -> 0.3, () -> 0.2);
        Path path = Path.from(START).curveTo(35, -12.75, 32, -19.75).turnTo(220).build();
        return sequence(robot.drive.follow(path), number % 3 == 0 ? robot.drive.findWayTo(-44, -12.75, 0) : robot.drive.goTo(START));
    }
}
