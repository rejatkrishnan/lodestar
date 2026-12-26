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
 * programs in the background while the real one waits for START. It has a world of its own, and nothing that it does is kept.
 */
public final class WarmUp {
    /** After so many programs, nothing gets any quicker. */
    static final int PROGRAMS = 200;

    /** Each of them is about its first second, because later loops do the same over and over. */
    private static final int LOOPS = 100, BEFORE_START = 20;
    private static final double LOOP_SECONDS = 0.010;

    /** What Auto Tune finds for the simulated robot. */
    private static final RobotCalibration TUNED = RobotCalibration.parse("version=2; tuned=true; odometry=two wheels;"
            + "drive.kS.forward=0.98; drive.kS.strafe=1.75; drive.kS.turn=1.3; drive.kV.forward=0.1737; drive.kV.strafe=0.1745;"
            + "drive.kV.turn=2.337; drive.kA.forward=0.0331; drive.kA.strafe=0.0344; drive.kA.turn=0.2; drive.latency=0.016;"
            + "drive.batterySag=0.0326; drive.holds=1.24; drive.maxAccel.forward=194; drive.maxAccel.strafe=176; drive.maxAccel.turn=29.8;"
            + "drive.maxBrake.forward=251; drive.maxBrake.strafe=249; drive.weight.forward=0.025; drive.weight.left=-0.008;"
            + "drive.weight.twist=0.001; encoder.inches.forward=0.024; encoder.inches.strafe=0.02377; encoder.ticks.turn=558.9;"
            + "encoder.frontLeft.reversed=true; encoder.frontRight.reversed=false; encoder.backLeft.reversed=true;"
            + "encoder.backRight.reversed=false; motor.frontLeft.reversed=true; motor.frontRight.reversed=false;"
            + "motor.backLeft.reversed=true; motor.backRight.reversed=false; pod.forward.left=3.239; pod.forward.reversed=false;"
            + "pod.strafe.forward=-4.218; pod.strafe.reversed=false; pod.forwardRight.left=0; pod.forwardRight.reversed=false");

    /** Any robot will do. This one has what most of the code is about. */
    static final class Stand extends LodestarRobot {
        final PositionMotor lift = add(PositionMotor.lift("lift").ticksPerUnit(100).limits(0, 20));
        final Flywheel launcher = add(new Flywheel("launcher").ticksPerTurn(28));

        Stand() {
            motors("frontLeft", "frontRight", "backLeft", "backRight");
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

    private volatile boolean over;

    WarmUp() {}

    /** Begins, or goes on where it was last interrupted. Call this once INIT has been pressed and the robot has found its hardware. */
    public static synchronized void begin() {
        end();
        if (done >= PROGRAMS) return;
        now = new WarmUp();
        Thread thread = new Thread(now::run, "Lodestar warm-up");
        thread.setDaemon(true);
        thread.setPriority(Thread.MIN_PRIORITY);
        thread.start();
    }

    /** Stops within one loop. Call this when START is pressed, because then the robot needs the whole processor. */
    public static synchronized void end() {
        if (now != null) now.over = true;
        now = null;
    }

    /** As if the app had just started. For tests. */
    static synchronized void startOver() {
        end();
        done = 0;
    }

    /** How much of it is done, from 0 to 1. */
    public static synchronized double share() {
        return (double) done / PROGRAMS;
    }

    private void run() {
        try {
            while (!over) {
                int next;
                synchronized (WarmUp.class) {
                    next = done;
                }
                if (next >= PROGRAMS) return;
                drive(next);
                synchronized (WarmUp.class) {
                    if (!over) done++;
                }
            }
        } catch (RuntimeException | Error e) { // anything that nobody catches would end the whole app
            // Then the first seconds are a little slower, and nothing else.
        }
    }

    /** One program: from INIT to a second after START. */
    Stand drive(int number) {
        SimHardware world = new SimHardware(new SimConfig(), number);
        world.saveCalibration(TUNED);
        world.logs = NOWHERE;
        Stand robot = new Stand();
        world.expansionHub.plugIn("frontLeft", "frontRight", "backLeft", "backRight");
        robot.connect(world);
        world.matchMechanisms(robot);
        for (int i = 0; i < BEFORE_START && !over; i++) {
            robot.loopBeforeStart(true);
            world.advance(LOOP_SECONDS);
        }
        robot.started(true);
        robot.drive.setPose(Pose.ZERO);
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

    /** Every third time, a driver has the sticks. */
    private static Command moves(Stand robot, int number) {
        if (number % 3 == 2) return robot.drive.sticks(() -> 0.7, () -> 0.3, () -> 0.2);
        Path path = Path.from(Pose.ZERO).curveTo(9, 0, 12, 7).turnTo(40).build();
        return sequence(robot.drive.follow(path), robot.drive.goTo(0, 0, 0));
    }
}
