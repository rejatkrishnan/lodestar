package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorController;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.PWMOutput;
import com.qualcomm.robotcore.hardware.PWMOutputController;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoController;
import com.qualcomm.robotcore.hardware.SwitchableLight;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import java.lang.reflect.Array;
import java.lang.reflect.Constructor;
import java.lang.reflect.Field;
import java.lang.reflect.InvocationHandler;
import java.lang.reflect.InvocationTargetException;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.HashMap;
import java.util.IdentityHashMap;
import java.util.Iterator;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.SortedSet;
import java.util.function.DoubleSupplier;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

/**
 * The hardwareMap of a program whose robot drives in a simulated world. All that the rest of its code asks for is only pretended: motors turn
 * as fast as they are told, servos are where they were sent, and sensors feel nothing.
 *
 * <p>In a dry run there is a real robot, too. Its sensors and cameras stay what they are, so that somebody can hold something in front of them.
 * But the program never gets anything real that could move, and no real gyro, because only the simulated robot turns. Once the dry run is over,
 * everything that it still holds on to is real, see {@link #end}.
 */
public final class PretendHardware extends HardwareMap {
    /** Whatever is one of these is never real. */
    private static final List<Class<?>> PRETENDED = Arrays.asList(DcMotorEx.class, DcMotor.class, CRServo.class, DcMotorSimple.class, Servo.class,
            IMU.class, DcMotorController.class, ServoController.class, PwmControl.class, PWMOutput.class, PWMOutputController.class);

    /** Often a device can do more than a program first asks for, and then the program treats it as something else. */
    private static final Class<?>[][] FAMILIES = {{DcMotorEx.class}, {CRServo.class, PwmControl.class}, {Servo.class, PwmControl.class},
            {ColorSensor.class, NormalizedColorSensor.class, DistanceSensor.class, SwitchableLight.class}};

    /** These packages have classes that can be made without a hub. */
    private static final List<String> PLAIN = Arrays.asList("com.qualcomm.robotcore.hardware", "com.qualcomm.hardware.rev");

    private static final String BATTERY = "Control Hub";

    private final Map<String, Object> made = new HashMap<>();
    private final Map<Object, String> names = new IdentityHashMap<>(); // of those that were made
    private final Set<String> missing = Collections.synchronizedSet(new LinkedHashSet<>());
    private final DoubleSupplier heading;
    private final HardwareMap real;
    private volatile boolean over;

    /**
     * @param heading where the robot faces, in degrees
     * @param real what the robot has, or null if there is only a computer
     */
    public PretendHardware(DoubleSupplier heading, HardwareMap real) {
        super(real == null ? null : real.appContext, null); // nobody tells it about other OpModes
        this.heading = heading;
        this.real = real;
        try {
            for (Field f : HardwareMap.class.getFields()) {
                if (f.getType() == DeviceMapping.class) f.set(this, new Kind<>(((DeviceMapping<?>) f.get(this)).getDeviceTypeClass()));
            }
        } catch (IllegalAccessException e) {
            throw new IllegalStateException(e);
        }
    }

    /**
     * Ends a dry run. Many teams keep their robot in static variables, so the next program may go on with what this one has got from here, and
     * that can be a match. From now on, every pretended motor is only a name for the real one, and so are all the others.
     */
    public void end() {
        over = real != null;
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

        @Override
        public Set<Map.Entry<String, D>> entrySet() {
            Map<String, D> all = new HashMap<>();
            for (String each : getAllNames(getDeviceTypeClass())) all.put(each, get(each));
            return all.entrySet();
        }

        @Override
        public boolean contains(String name) {
            return getAllNames(getDeviceTypeClass()).contains(name.trim());
        }

        @Override
        public int size() {
            return getAllNames(getDeviceTypeClass()).size();
        }
    }

    // ---- What programs ask for -------------------------------------------------------------------------------

    /**
     * What a program has asked for although the robot configuration doesn't have it, in words. The robot may not be finished yet, so the dry run
     * goes on with something pretended.
     */
    public List<String> missing() {
        synchronized (missing) { // nobody who only looks has to wait until a sensor has started
            return new ArrayList<>(missing);
        }
    }

    @Override
    public synchronized <T> T get(Class<? extends T> type, String name) {
        if (over) return real.get(type, name);
        T device = tryGet(type, name);
        if (device != null) return device;
        String kind = type.getSimpleName();
        if (real == null || realOne(type, name) != null) {
            throw new IllegalArgumentException("A simulated robot has no " + kind + " called \"" + name + "\". Leave it out there:  if"
                    + " (!robot.hardware().isSimulated()) { ... = hardwareMap.get(" + kind + ".class, \"" + name + "\"); }");
        }
        String problem = "There is no " + kind + " called \"" + name + "\" in the robot configuration";
        device = pretend(type, name.trim(), null);
        if (device == null) throw new IllegalArgumentException(problem + ".");
        missing.add(problem + ", so this one is pretended. On the real robot, the program ends with an error there.");
        return device;
    }

    @Override
    public synchronized <T> T tryGet(Class<? extends T> type, String name) {
        if (over) return real.tryGet(type, name);
        if (real == null) return pretend(type, name.trim(), null);
        HardwareDevice device = realOne(type, name);
        return device == null ? null : give(type, device, name.trim());
    }

    @Override
    public synchronized HardwareDevice get(String name) {
        if (over) return real.get(name);
        HardwareDevice device = realOne(HardwareDevice.class, name);
        return device == null ? super.get(name) : give(HardwareDevice.class, device, name.trim()); // the other one says what is wrong
    }

    /** Without a robot, nobody knows which ones there are. But each has a battery, and programs take whichever sensor for it comes first. */
    @Override
    public synchronized <T> List<T> getAll(Class<? extends T> type) {
        if (over) return real.getAll(type);
        List<T> all = new ArrayList<>();
        if (real == null && type == VoltageSensor.class) all.add(get(type, BATTERY));
        for (HardwareDevice each : realOnes(type)) {
            Iterator<String> its = real.getNamesOf(each).iterator();
            if (its.hasNext()) all.add(give(type, each, its.next()));
        }
        return all;
    }

    @Override
    public SortedSet<String> getAllNames(Class<? extends HardwareDevice> type) {
        return real == null ? super.getAllNames(type) : real.getAllNames(type);
    }

    @Override
    public synchronized Set<String> getNamesOf(HardwareDevice device) {
        String its = names.get(device);
        return its != null ? Collections.singleton(its) : real == null ? super.getNamesOf(device) : real.getNamesOf(device);
    }

    @Override
    public Iterator<HardwareDevice> iterator() {
        return this.<HardwareDevice>getAll(HardwareDevice.class).iterator();
    }

    @Override
    public int size() {
        return real == null ? super.size() : real.size();
    }

    // ---- What they get ---------------------------------------------------------------------------------------

    /** All devices of this kind on the real robot. Looking at them like this doesn't start any. */
    private List<HardwareDevice> realOnes(Class<?> type) {
        List<HardwareDevice> all = new ArrayList<>();
        if (real != null) for (HardwareDevice each : real.unsafeIterable()) if (type.isInstance(each)) all.add(each);
        return all;
    }

    private HardwareDevice realOne(Class<?> type, String name) {
        for (HardwareDevice each : realOnes(type)) if (real.getNamesOf(each).contains(name.trim())) return each;
        return null;
    }

    /** Gives a program this device of the real robot, or something that stands in for it. */
    private <T> T give(Class<? extends T> type, HardwareDevice device, String name) {
        for (Class<?> each : PRETENDED) {
            if (each.isInstance(device)) return type.cast(pretend(type.isAssignableFrom(each) ? each : type, name, device));
        }
        real.tryGet(device.getClass(), name); // starts it, if nobody has done that yet
        return type.cast(device);
    }

    /** @param instead the real one that it stands in for, or null */
    private <T> T pretend(Class<? extends T> type, String name, HardwareDevice instead) {
        Class<?>[] family = {type};
        for (Class<?>[] each : FAMILIES) {
            if (!Arrays.asList(each).stream().anyMatch(type::isAssignableFrom)) continue;
            family = each;
            break;
        }
        String key = name + " " + family[0].getName();
        Object device = made.get(key);
        if (device == null) {
            device = type.isInterface() ? standIn(name, instead, family) : without(type, name, instead);
            if (device == null) return null;
            made.put(key, device);
            names.put(device, name);
        }
        return type.cast(device);
    }

    private Object standIn(String name, HardwareDevice instead, Class<?>... types) {
        InvocationHandler does = types[0] == DcMotorEx.class ? new Motor(name, instead) : types[0] == IMU.class ? new Gyro(name, instead)
                : new Device(name, instead);
        return Proxy.newProxyInstance(getClass().getClassLoader(), types, does);
    }

    /** Makes a device that is not an interface, but works through one. Returns null if that is not possible. */
    private Object without(Class<?> type, String name, HardwareDevice instead) {
        if (type.getPackage() == null || !PLAIN.contains(type.getPackage().getName())) return null;
        for (Constructor<?> c : type.getConstructors()) {
            Class<?>[] needs = c.getParameterTypes();
            Object[] given = new Object[needs.length];
            boolean talks = false; // such sensors do nothing but talk to their chips, and nobody could answer
            for (int i = 0; i < needs.length; i++) {
                talks |= needs[i].getSimpleName().startsWith("I2c");
                given[i] = partOf(name, instead, needs[i]);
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

    /** Motors and servos work through a controller, and through one of its ports. A pretended one stands for the same port. */
    private Object partOf(String name, HardwareDevice instead, Class<?> type) {
        boolean motor = instead instanceof DcMotor, servo = instead instanceof Servo, turns = instead instanceof CRServo;
        if (type == int.class && (motor || servo || turns)) {
            return motor ? ((DcMotor) instead).getPortNumber() : servo ? ((Servo) instead).getPortNumber() : ((CRServo) instead).getPortNumber();
        }
        if (!type.isInterface()) return nothing(type);
        HardwareDevice controller = motor ? ((DcMotor) instead).getController() : servo ? ((Servo) instead).getController()
                : turns ? ((CRServo) instead).getController() : null;
        return Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[] {type}, new Device(name, controller));
    }

    /** What something of this type says that knows nothing. */
    private Object nothing(Class<?> type) {
        if (type == void.class) return null;
        if (type.isPrimitive()) return Array.get(Array.newInstance(type, 1), 0);
        if (type.isArray()) return Array.newInstance(type.getComponentType(), 0);
        if (type.isEnum()) return type.getEnumConstants()[0];
        if (type.isInterface()) return Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[] {type}, new Device("Pretended", null));
        try {
            return type.getConstructor().newInstance();
        } catch (ReflectiveOperationException | RuntimeException | LinkageError e) {
            return null;
        }
    }

    /**
     * Remembers what it is told, so that {@code getPosition()} says what {@code setPosition(...)} was given. And if it stands in for a controller,
     * {@code getServoPosition(port)} says what came after the port in {@code setServoPosition(port, ...)}.
     */
    private class Device implements InvocationHandler {
        private final String name;
        final HardwareDevice instead; // the real one that it stands in for, or null
        private final Map<String, Object[]> told = new HashMap<>();
        private boolean isReal;

        Device(String name, HardwareDevice instead) {
            this.name = name;
            this.instead = instead;
        }

        @Override
        public final synchronized Object invoke(Object self, Method method, Object[] args) throws Throwable {
            String what = method.getName();
            if (what.equals("equals")) return self == args[0];
            if (over && method.getDeclaringClass() != Object.class) return toTheRealOne(method, args);
            Object says = answer(what, args);
            if (says != null) return says;
            if (what.startsWith("set") && args != null) told.put(what.substring(3), args);
            Object known = what.startsWith("get") ? told(what.substring(3), args == null ? 0 : args.length) : null;
            Object none = nothing(method.getReturnType());
            boolean fits = known != null && (method.getReturnType().isInstance(known) || none != null && none.getClass() == known.getClass());
            return fits ? known : none;
        }

        private Object toTheRealOne(Method method, Object[] args) throws Throwable {
            if (!method.getDeclaringClass().isInstance(instead)) {
                throw new IllegalStateException("The dry run is over, and the robot configuration has no " + method.getDeclaringClass().getSimpleName()
                        + " called \"" + name + "\".");
            }
            if (!isReal) becomesReal();
            isReal = true;
            try {
                return method.invoke(instead, args);
            } catch (InvocationTargetException e) {
                throw e.getCause();
            }
        }

        /** Gets the real one ready for its first call. */
        void becomesReal() {}

        /** What it was told about something, or null. */
        final Object told(String about, int which) {
            Object[] all = told.get(about);
            return all == null || which >= all.length ? null : all[which];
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
    private final class Motor extends Device {
        private static final double TOP = 2800; // ticks per second
        private static final int CLOSE = 10; // ticks

        private double position, speed, wanted, at = System.nanoTime();

        Motor(String name, HardwareDevice instead) {
            super(name, instead);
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
                case "getMotorType": // some programs ask it how many ticks a turn has
                    return instead instanceof DcMotor ? ((DcMotor) instead).getMotorType() : null;
                default:
                    return super.answer(what, args);
            }
        }

        private boolean goesSomewhere() {
            return told("Mode", 0) == DcMotor.RunMode.RUN_TO_POSITION;
        }

        private double left() {
            Object target = told("TargetPosition", 0);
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
        private IMU.Parameters mount; // how the hub sits in the robot, as far as somebody has said that

        Gyro(String name, HardwareDevice instead) {
            super(name, instead);
        }

        @Override
        void becomesReal() {
            real.tryGet(instead.getClass(), real.getNamesOf(instead).iterator().next()); // starts it, if nobody has done that yet
            if (mount != null) ((IMU) instead).initialize(mount);
        }

        @Override
        Object answer(String what, Object[] args) {
            switch (what) {
                case "initialize":
                    mount = (IMU.Parameters) args[0];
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
