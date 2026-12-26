package io.github.rejatkrishnan.lodestar.sim;

import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.control.Drivetrain;
import io.github.rejatkrishnan.lodestar.hardware.CrServoIO;
import io.github.rejatkrishnan.lodestar.hardware.Encoder;
import io.github.rejatkrishnan.lodestar.hardware.Level;
import io.github.rejatkrishnan.lodestar.hardware.MotorIO;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.hardware.ServoIO;
import io.github.rejatkrishnan.lodestar.localization.Odometry;
import io.github.rejatkrishnan.lodestar.localization.TagCamera;
import java.lang.reflect.Array;
import java.lang.reflect.InvocationHandler;
import java.lang.reflect.InvocationTargetException;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;
import java.util.Arrays;
import java.util.List;
import java.util.function.DoubleSupplier;

/** Stands in for a simulated robot that several threads use, and for each of its parts. Every call waits until the others are done. */
final class Shared implements InvocationHandler {
    /** What a robot is made of. Everything else that the hardware hands out does not change any more, or looks after itself. */
    private static final List<Class<?>> PARTS = Arrays.asList(Clock.class, Drivetrain.class, Odometry.class, TagCamera.class,
            DoubleSupplier.class, Encoder.class, Level.class, MotorIO.class, ServoIO.class, CrServoIO.class);

    private final SimHardware world;
    private final Object real;

    private Shared(SimHardware world, Object real) {
        this.world = world;
        this.real = real;
    }

    static RobotHardware of(SimHardware world) {
        return (RobotHardware) standIn(RobotHardware.class, world, world);
    }

    private static Object standIn(Class<?> type, SimHardware world, Object real) {
        return Proxy.newProxyInstance(Shared.class.getClassLoader(), new Class<?>[] {type}, new Shared(world, real));
    }

    @Override
    public Object invoke(Object self, Method method, Object[] args) throws Throwable {
        if (method.getName().equals("equals")) return self == args[0];
        synchronized (world) {
            if (method.getName().equals("driveEncoders")) { // the robot knows these by their class, so nothing can stand in for them
                return world.driveEncoders((String[]) args[0], (RobotCalibration) args[1], (RobotHardware) self);
            }
            try {
                return shared(method.getReturnType(), method.invoke(real, args));
            } catch (InvocationTargetException e) {
                throw e.getCause();
            }
        }
    }

    private Object shared(Class<?> type, Object part) {
        if (part == null) return null;
        if (PARTS.contains(type)) return standIn(part instanceof Encoder ? Encoder.class : type, world, part);
        Class<?> each = type.getComponentType();
        if (!PARTS.contains(each)) return part;
        Object[] parts = (Object[]) part, all = (Object[]) Array.newInstance(each, parts.length);
        for (int i = 0; i < all.length; i++) all[i] = shared(each, parts[i]);
        return all;
    }
}
