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
        ROUGH_DAY
    }

    final SimConfig config = new SimConfig();
    final SimHardware hardware;
    /** Whether something bumps into the robot on the way. */
    final boolean pushed;

    private final Random random;
    private double loop = 0.010, jitter = 0;

    World(Kind kind, long day) {
        random = new Random(day * 7919 + 13);
        pushed = kind == Kind.PUSHED;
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
        }
        hardware = new SimHardware(config, day);
        boolean asTuned = kind == Kind.AS_TUNED;
        hardware.pods.scaleError = asTuned ? 0 : between(-0.002, 0.002);
        hardware.pods.gyroScale = asTuned ? 0 : between(-0.001, 0.001);
        hardware.pods.gyroDrift = asTuned ? 0 : between(-0.0001, 0.0001);
    }

    private double between(double low, double high) {
        return low + (high - low) * random.nextDouble();
    }

    /** Lets one loop's worth of time pass. */
    void advance() {
        hardware.advance(loop * (1 + jitter * (random.nextDouble() - 0.5)));
    }

    double seconds() {
        return hardware.sim.seconds();
    }

    Pose truePose() {
        return hardware.sim.truePose();
    }
}
