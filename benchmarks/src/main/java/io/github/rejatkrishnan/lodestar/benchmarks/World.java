package io.github.rejatkrishnan.lodestar.benchmarks;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.Random;

/** One simulated robot on one simulated day. The same number gives both libraries the same day. */
final class World {
    /** What changes between days. */
    enum Kind {
        /** The robot exactly as it was tuned. */
        AS_TUNED,
        /** Small differences in battery, weight, floor, motors, wheels and loop time. */
        MATCH_DAY,
        /** A match day on which another robot shoves this one sideways part way along. */
        PUSHED,
        /** A tired battery, a much heavier robot, a slippery floor and slow loops. */
        ROUGH_DAY,
        /** A match day for a tall robot, which rocks on its wheels when it is pushed. */
        TALL_ROBOT
    }

    /** What can fail on the way. It stays like that. */
    enum Trouble {
        NONE,
        /** The Pinpoint stops answering. */
        PINPOINT_DIES,
        FORWARD_WHEEL_JAMS,
        STRAFE_WHEEL_JAMS,
        /** The power cable of a drive motor comes off, each day that of another one. */
        MOTOR_DIES,
        /** Two drive motors have each other's cables, each day another two. That is so from the start. */
        CABLES_EXCHANGED,
        /** The Expansion Hub has no power for a moment, and the odometry is plugged into it. The drive motors are not. */
        HUB_WITHOUT_POWER
    }

    /** So many seconds pass until the hub works again. */
    static final double MOMENT = 0.3;

    /** The six pairs that four drive motors make. */
    private static final int[][] PAIRS = {{0, 1}, {0, 2}, {0, 3}, {1, 2}, {1, 3}, {2, 3}};

    final SimConfig config = new SimConfig();
    final SimHardware hardware;
    /** Which way something shoves the robot on its way: 1 to the left, -1 to the right, and 0 if nothing does. */
    final int shove;

    /** What happens half way along each path, and whether it has happened yet. */
    Trouble trouble = Trouble.NONE;
    boolean inTrouble;
    private double troubleSince;

    private final long day;
    private final Random random;
    private double loop = 0.010, jitter = 0;

    /** A new robot on the day it is tuned. */
    static World workshop(boolean tall) {
        return new World(Kind.AS_TUNED, tall, 1);
    }

    World(Kind kind, long day) {
        this(kind, kind == Kind.TALL_ROBOT, day);
    }

    private World(Kind kind, boolean tall, long day) {
        this.day = day;
        random = new Random(day * 7919 + 13);
        if (tall) makeTall();
        shove = kind != Kind.PUSHED ? 0 : day % 2 == 0 ? 1 : -1;
        if (kind != Kind.AS_TUNED) {
            boolean rough = kind == Kind.ROUGH_DAY;
            config.batteryVolts = rough ? between(11.4, 12.4) : between(12.0, 13.6);
            double heavier = rough ? between(0.15, 0.35) : between(-0.03, 0.15);
            config.mass *= 1 + heavier;
            config.inertia *= 1 + heavier;
            config.grip = rough ? between(0.58, 0.75) : between(0.72, 0.95);
            config.comForward += between(-0.02, 0.02);
            config.comLeft += between(-0.02, 0.02);
            for (int i = 0; i < 4; i++) config.motorStrength[i] *= between(0.95, 1.05);
            loop = rough ? between(0.020, 0.040) : between(0.008, 0.020);
            jitter = 0.4;
            if (tall) {
                config.rockFrequency *= between(0.9, 1.1);
                config.rockShare *= between(0.85, 1.15);
            }
        }
        hardware = new SimHardware(config, day);
        boolean asTuned = kind == Kind.AS_TUNED;
        hardware.pods.scaleError = asTuned ? 0 : between(-0.002, 0.002);
        hardware.pods.gyroScale = asTuned ? 0 : between(-0.001, 0.001);
        hardware.pods.gyroDrift = asTuned ? 0 : between(-0.0001, 0.0001);
    }

    /** Its weight is higher up and it rocks on its wheels, about as much as the first real robot that Lodestar drove. */
    private void makeTall() {
        config.comHeight = 0.17;
        config.commandDelay = 0.020;
        config.rockFrequency = 10.5;
        config.rockShare = 1.4;
    }

    private double between(double low, double high) {
        return low + (high - low) * random.nextDouble();
    }

    /** Lets one loop's worth of time pass. */
    void advance() {
        hardware.advance(loop * (1 + jitter * (random.nextDouble() - 0.5)));
    }

    void startTrouble() {
        inTrouble = true;
        troubleSince = seconds();
        if (trouble == Trouble.PINPOINT_DIES) hardware.loseOdometry(1000);
        if (trouble == Trouble.FORWARD_WHEEL_JAMS) hardware.pods.forwardRolls = 0;
        if (trouble == Trouble.STRAFE_WHEEL_JAMS) hardware.pods.strafeRolls = 0;
        if (trouble == Trouble.MOTOR_DIES) hardware.motorCables[(int) (day % 4)] = false;
        if (trouble == Trouble.CABLES_EXCHANGED) {
            int[] pair = PAIRS[(int) (day % 6)];
            hardware.motorNames[pair[0]] = pair[1];
            hardware.motorNames[pair[1]] = pair[0];
        }
        if (trouble == Trouble.HUB_WITHOUT_POWER) hardware.expansionHub.losePower(MOMENT);
    }

    /** True once the hub has its power again. */
    boolean hubIsBack() {
        return inTrouble && seconds() >= troubleSince + MOMENT;
    }

    double seconds() {
        return hardware.sim.seconds();
    }

    Pose truePose() {
        return hardware.sim.truePose();
    }
}
