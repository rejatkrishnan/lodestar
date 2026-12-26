package io.github.rejatkrishnan.lodestar.simulator;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.SwitchableLight;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import java.lang.reflect.Array;
import java.lang.reflect.Constructor;
import java.lang.reflect.Field;
import java.lang.reflect.InvocationHandler;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.Iterator;
import java.util.List;
import java.util.Map;
import java.util.function.DoubleSupplier;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

/**
 * The hardwareMap of an OpMode that a team has written in its own way. The robot that it gives to Lodestar drives in a simulated world. All
 * that the rest of its code asks for is only pretended: motors turn as fast as they are told, servos are where they were sent, and sensors
 * feel nothing.
 */
final class PretendHardware extends HardwareMap {
    /** Often a device can do more than a program first asks for, and then the program treats it as something else. */
    private static final Class<?>[][] FAMILIES = {{DcMotorEx.class}, {CRServo.class, PwmControl.class}, {Servo.class, PwmControl.class},
            {ColorSensor.class, NormalizedColorSensor.class, DistanceSensor.class, SwitchableLight.class}};

    /** These packages have classes that can be made without a hub. */
    private static final List<String> PLAIN = Arrays.asList("com.qualcomm.robotcore.hardware", "com.qualcomm.hardware.rev");

    private static final String BATTERY = "Control Hub";

    private final Map<String, Object> made = new HashMap<>();
    private final DoubleSupplier heading;

    /** @param heading where the robot faces, in degrees */
    PretendHardware(DoubleSupplier heading) {
        super(null, null); // nobody tells it about other OpModes
        this.heading = heading;
        try {
            for (Field f : HardwareMap.class.getFields()) {
                if (f.getType() == DeviceMapping.class) f.set(this, new Kind<>(((DeviceMapping<?>) f.get(this)).getDeviceTypeClass()));
            }
        } catch (IllegalAccessException e) {
            throw new IllegalStateException(e);
        }
    }

    /** What programs know as {@code hardwareMap.dcMotor}, {@code hardwareMap.servo} and so on. */
    private final class Kind<D extends HardwareDevice> extends DeviceMapping<D> {
        Kind(Class<D> type) {
            super(type);
        }

        @Override
        public D get(String name) {
            return PretendHardware.this.get(getDeviceTypeClass(), name);
        }

        @Override
        public Iterator<D> iterator() {
            return PretendHardware.this.<D>getAll(getDeviceTypeClass()).iterator();
        }
    }

    /** Nobody knows which ones there are. But each robot has a battery, and programs take whichever sensor for it comes first. */
    @Override
    public <T> List<T> getAll(Class<? extends T> type) {
        List<T> all = new ArrayList<>();
        if (type == VoltageSensor.class) all.add(get(type, BATTERY));
        return all;
    }

    @Override
    public <T> T get(Class<? extends T> type, String name) {
        T device = tryGet(type, name);
        if (device != null) return device;
        String kind = type.getSimpleName();
        throw new IllegalArgumentException("The simulator has no " + kind + " called \"" + name + "\". Leave it out there:  if"
                + " (!robot.hardware().isSimulated()) { ... = hardwareMap.get(" + kind + ".class, \"" + name + "\"); }");
    }

    @Override
    public synchronized <T> T tryGet(Class<? extends T> type, String name) {
        Class<?>[] family = {type};
        for (Class<?>[] each : FAMILIES) {
            if (!Arrays.asList(each).stream().anyMatch(type::isAssignableFrom)) continue;
            family = each;
            break;
        }
        String key = name.trim() + " " + family[0].getName();
        Object device = made.get(key);
        if (device == null) {
            device = type.isInterface() ? standIn(name.trim(), family) : without(type);
            made.put(key, device);
        }
        return type.cast(device);
    }

    private Object standIn(String name, Class<?>... types) {
        InvocationHandler does = types[0] == DcMotorEx.class ? new Motor(name) : types[0] == IMU.class ? new Gyro(name) : new Device(name);
        return Proxy.newProxyInstance(getClass().getClassLoader(), types, does);
    }

    /** Makes a device that is not an interface, but works through one. Returns null if that is not possible. */
    private Object without(Class<?> type) {
        if (type.getPackage() == null || !PLAIN.contains(type.getPackage().getName())) return null;
        for (Constructor<?> c : type.getConstructors()) {
            Class<?>[] needs = c.getParameterTypes();
            Object[] given = new Object[needs.length];
            boolean talks = false; // such sensors do nothing but talk to their chips, and nobody could answer
            for (int i = 0; i < needs.length; i++) {
                talks |= needs[i].getSimpleName().startsWith("I2c");
                given[i] = nothing(needs[i]);
            }
            if (talks) continue;
            try {
                return c.newInstance(given);
            } catch (ReflectiveOperationException | RuntimeException | LinkageError e) {
                // Then with the next constructor.
            }
        }
        return null;
    }

    /** What something of this type says that knows nothing. */
    private static Object nothing(Class<?> type) {
        if (type == void.class) return null;
        if (type.isPrimitive()) return Array.get(Array.newInstance(type, 1), 0);
        if (type.isArray()) return Array.newInstance(type.getComponentType(), 0);
        if (type.isEnum()) return type.getEnumConstants()[0];
        if (type.isInterface()) return Proxy.newProxyInstance(Device.class.getClassLoader(), new Class<?>[] {type}, new Device("Pretended"));
        try {
            return type.getConstructor().newInstance();
        } catch (ReflectiveOperationException | RuntimeException | LinkageError e) {
            return null;
        }
    }

    /** Remembers what it is told, so that {@code getPosition()} says what {@code setPosition(...)} was given. */
    private static class Device implements InvocationHandler {
        private final String name;
        final Map<String, Object> told = new HashMap<>();

        Device(String name) {
            this.name = name;
        }

        @Override
        public final synchronized Object invoke(Object self, Method method, Object[] args) {
            String what = method.getName();
            Object says = what.equals("equals") ? (Object) (self == args[0]) : answer(what, args);
            if (says != null) return says;
            if (what.startsWith("set") && args != null) told.put(what.substring(3), args[0]);
            Object known = what.startsWith("get") ? told.get(what.substring(3)) : null, none = nothing(method.getReturnType());
            boolean fits = known != null && (method.getReturnType().isInstance(known) || none != null && none.getClass() == known.getClass());
            return fits ? known : none;
        }

        /** Returns null if there is nothing special about it. */
        Object answer(String what, Object[] args) {
            switch (what) {
                case "hashCode":
                    return System.identityHashCode(this);
                case "toString":
                case "getDeviceName":
                    return name;
                case "getState": // of a port with nothing plugged in, or with a button that nobody presses
                    return true;
                case "getDistance":
                    return DistanceSensor.distanceOutOfRange;
                case "getVoltage":
                    return 12.5;
                case "getMaxAnalogInputVoltage":
                    return 3.3;
                default:
                    return null;
            }
        }
    }

    /** A motor that turns just as fast as it is told. */
    private static final class Motor extends Device {
        private static final double TOP = 2800; // ticks per second
        private static final int CLOSE = 10; // ticks

        private double position, speed, wanted, at = System.nanoTime();

        Motor(String name) {
            super(name);
        }

        @Override
        Object answer(String what, Object[] args) {
            turn();
            switch (what) {
                case "setPower":
                    wanted = TOP * (Double) args[0];
                    return null;
                case "setVelocity":
                    wanted = (Double) args[0];
                    return null;
                case "setMode":
                    if (args[0] == DcMotor.RunMode.STOP_AND_RESET_ENCODER) position = wanted = 0;
                    return null;
                case "getCurrentPosition":
                    return (int) Math.rint(position);
                case "getVelocity":
                    return speed;
                case "isBusy":
                    return goesSomewhere() && Math.abs(left()) > CLOSE;
                default:
                    return super.answer(what, args);
            }
        }

        private boolean goesSomewhere() {
            return told.get("Mode") == DcMotor.RunMode.RUN_TO_POSITION;
        }

        private double left() {
            Object target = told.get("TargetPosition");
            return target == null ? 0 : (Integer) target - position;
        }

        /** Does what it was told until now. */
        private void turn() {
            double now = System.nanoTime(), seconds = (now - at) * 1e-9;
            if (seconds <= 0) return;
            at = now;
            speed = wanted;
            if (goesSomewhere()) speed = Math.copySign(Math.min(Math.abs(wanted), Math.abs(left()) / seconds), left());
            position += speed * seconds;
        }
    }

    /** The gyro of the hub turns with the simulated robot. */
    private final class Gyro extends Device {
        private double zero;

        Gyro(String name) {
            super(name);
        }

        @Override
        Object answer(String what, Object[] args) {
            switch (what) {
                case "initialize":
                    return true;
                case "resetYaw":
                    zero = heading.getAsDouble();
                    return null;
                case "getRobotYawPitchRollAngles":
                    double yaw = AngleUnit.normalizeDegrees(heading.getAsDouble() - zero);
                    return new YawPitchRollAngles(AngleUnit.DEGREES, yaw, 0, 0, System.nanoTime());
                default:
                    return super.answer(what, args);
            }
        }
    }
}
