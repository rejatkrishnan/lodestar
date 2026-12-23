package io.github.rejatkrishnan.lodestar;

import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.localization.Odometry;
import io.github.rejatkrishnan.lodestar.localization.PodCalibration;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.lang.reflect.InvocationTargetException;
import java.lang.reflect.Proxy;
import java.util.Random;

/**
 * Simulated hardware on which things take time, as they do on a real hub: restarting the Pinpoint takes a
 * third of a second, a long calculation takes as long as the test says, and the hub can stop for a moment.
 */
final class SlowHub {
    final RobotHardware hardware;
    private final SimHardware world;
    private final Random random = new Random(11);
    private double thinking, pauseChance, longestPause;
    private boolean asked;

    SlowHub(SimHardware world) {
        this.world = world;
        hardware = (RobotHardware) Proxy.newProxyInstance(
                SlowHub.class.getClassLoader(), new Class<?>[] {RobotHardware.class}, (proxy, method, args) -> {
                    if (method.getName().equals("clock")) return (Clock) this::seconds;
                    try {
                        Object result = method.invoke(world, args);
                        return method.getName().equals("pinpoint") ? slowToRestart((Odometry) result) : result;
                    } catch (InvocationTargetException e) {
                        throw e.getCause();
                    }
                });
    }

    /** Makes the code that runs after the next look at the clock take this long. */
    void thinkFor(double seconds) {
        thinking = seconds;
        asked = false;
    }

    /** Makes the hub stop now and then, right between reading the odometry and looking at the clock. */
    void stopSometimes(double chance, double longest) {
        pauseChance = chance;
        longestPause = longest;
    }

    private double seconds() {
        if (asked && thinking > 0) {
            world.advance(thinking);
            thinking = 0;
        }
        asked = true;
        return world.clock().seconds();
    }

    private Odometry slowToRestart(Odometry real) {
        return new Odometry() {
            @Override
            public void update() {
                real.update();
                if (random.nextDouble() < pauseChance) world.advance(longestPause * random.nextDouble());
            }

            @Override
            public Pose pose() {
                return real.pose();
            }

            @Override
            public Twist velocity() {
                return real.velocity();
            }

            @Override
            public RawPods raw() {
                return real.raw();
            }

            @Override
            public void calibrate(PodCalibration calibration) {
                real.calibrate(calibration);
                world.advance(0.33);
                real.update();
            }
        };
    }
}
