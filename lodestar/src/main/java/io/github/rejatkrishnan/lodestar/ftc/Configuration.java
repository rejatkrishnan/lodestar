package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import io.github.rejatkrishnan.lodestar.hardware.DeviceSearch;
import io.github.rejatkrishnan.lodestar.hardware.MissingDevices;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import java.lang.reflect.InvocationTargetException;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;
import java.util.Arrays;
import java.util.Collection;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeSet;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

/**
 * Finds devices in the robot configuration, or explains what is wrong in words that a team can act on.
 *
 * <p>A name doesn't have to be spelled in the same way if nobody can take it for another one: "leftFront" also finds "Left_Front". And if a robot
 * has only one Pinpoint, OTOS, webcam or Limelight, that one is meant, whatever its name is.
 */
final class Configuration {
    /** What an encoder of its own may be in the robot configuration: a motor in a port without a motor, or something at an analog port. */
    static final List<Class<? extends HardwareDevice>> ENCODERS = Arrays.asList(AnalogInput.class, DcMotorEx.class);

    private final HardwareMap map;

    /** Under which name somebody has asked for the webcams and the other sensors, by their name in the robot configuration. */
    private final Map<String, String> sensors = new HashMap<>();

    Configuration(HardwareMap map) {
        this.map = map;
    }

    /** @param kind what a team calls it, such as "motor" */
    <T extends HardwareDevice> T find(Class<T> type, String kind, String name) {
        T device = map.tryGet(type, name);
        return device != null ? device : map.tryGet(type, nameOf(type, kind, name));
    }

    /** The same for a sensor, if a robot usually has only one of that kind. */
    <T extends HardwareDevice> T findSensor(Class<T> type, String kind, String name) {
        return map.tryGet(type, nameOfSensor(type, kind, name));
    }

    /** The same for something that may be a device of several types. If it is of more than one, the first one counts. */
    HardwareDevice findAny(List<Class<? extends HardwareDevice>> types, String kind, String name) {
        String its = nameOf(types, kind, name);
        for (Class<? extends HardwareDevice> type : types) {
            HardwareDevice device = map.getAllNames(type).contains(its) ? map.tryGet(type, its) : null;
            if (device != null) return device;
        }
        throw missing(namesOf(types), kind, name);
    }

    /** What the robot configuration calls a device that Robot.java calls {@code name}. */
    private String nameOf(Class<? extends HardwareDevice> type, String kind, String name) {
        return nameIn(map.getAllNames(type), kind, name);
    }

    private String nameOf(List<Class<? extends HardwareDevice>> types, String kind, String name) {
        return nameIn(namesOf(types), kind, name);
    }

    private Collection<String> namesOf(List<Class<? extends HardwareDevice>> types) {
        Collection<String> all = new TreeSet<>();
        for (Class<? extends HardwareDevice> type : types) all.addAll(map.getAllNames(type));
        return all;
    }

    private String nameIn(Collection<String> all, String kind, String name) {
        if (all.contains(name.trim())) return name.trim();
        String similar = null;
        for (String each : all) {
            if (!spelledAlike(each, name)) continue;
            if (similar != null) throw missing(all, kind, name); // it could be either of them
            similar = each;
        }
        if (similar == null) throw missing(all, kind, name);
        return similar;
    }

    private String nameOfSensor(Class<? extends HardwareDevice> type, String kind, String name) {
        String its;
        try {
            its = nameOf(type, kind, name);
        } catch (MissingDevices e) {
            Collection<String> all = map.getAllNames(type);
            if (all.size() != 1) throw e;
            its = all.iterator().next();
        }
        // Robot.java has two names, and there is only one of them. The one with the other name is missing.
        String before = sensors.put(its, name);
        if (before != null && !before.equals(name)) throw missing(map.getAllNames(type), kind, spelledAlike(its, before) ? name : before);
        return its;
    }

    /** Capital letters, spaces and signs don't count. */
    private static boolean spelledAlike(String a, String b) {
        return plain(a).equals(plain(b));
    }

    private static String plain(String name) {
        return name.toLowerCase(Locale.US).replaceAll("[^\\p{L}\\p{N}]", "");
    }

    private MissingDevices missing(Collection<String> all, String kind, String name) {
        return new MissingDevices(kind, name, all, typeOf(name));
    }

    /** What the robot configuration has under a name, such as "Servo", or null. */
    private String typeOf(String name) {
        for (HardwareDevice each : map.unsafeIterable()) { // unlike all other ways, this one doesn't start each sensor
            if (map.getNamesOf(each).contains(name.trim())) return each.getDeviceName();
        }
        return null;
    }

    /**
     * Stands in front of simulated hardware, and looks up every name that a robot asks it for. Nothing in the configuration is started for that,
     * apart from sensors in the robot. These are the real ones, so that somebody can hold something in front of them.
     *
     * @param search hears what is missing
     */
    RobotHardware lookUpFor(RobotHardware simulated, DeviceSearch search) {
        return (RobotHardware) Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[] {RobotHardware.class}, (self, method, args) -> {
            if (method.getName().equals("equals")) return self == args[0];
            if (method.getName().equals("sensor")) {
                HardwareDevice real = search.find(() -> findAny(FtcSensor.KINDS, "sensor", (String) args[0]));
                if (real != null) return new FtcSensor(real, null);
            }
            if (args != null) lookUp(method, args, search);
            try {
                return method.invoke(simulated, args);
            } catch (InvocationTargetException e) {
                throw e.getCause();
            }
        });
    }

    private void lookUp(Method method, Object[] args, DeviceSearch search) {
        switch (method.getName()) {
            case "motor":
            case "drivetrain":
            case "driveEncoders":
                lookUp(DcMotorEx.class, "motor", args, search);
                return;
            case "twoWheels":
            case "threeWheels":
                lookUp(DcMotorEx.class, "motor port", args, search);
                return;
            case "servo":
                lookUp(Servo.class, "servo", args, search);
                return;
            case "encoder":
                search.find(() -> nameOf(ENCODERS, "encoder", (String) args[0]));
                return;
            case "crServo":
                lookUp(CRServo.class, "continuous servo", args, search);
                return;
            case "pinpoint":
                lookUpSensor(GoBildaPinpointDriver.class, "goBILDA Pinpoint", args, search);
                return;
            case "otos":
                lookUpSensor(SparkFunOTOS.class, "SparkFun OTOS", args, search);
                return;
            case "webcam":
                lookUpSensor(WebcamName.class, "webcam", args, search);
                return;
            case "limelight":
                lookUpSensor(Limelight3A.class, "Limelight", args, search);
                return;
            default:
        }
    }

    /** @param args the names are among them, one by one or as an array */
    private void lookUp(Class<? extends HardwareDevice> type, String kind, Object[] args, DeviceSearch search) {
        for (Object each : args) {
            String[] names = each instanceof String[] ? (String[]) each : each instanceof String ? new String[] {(String) each} : new String[0];
            for (String name : names) search.find(() -> nameOf(type, kind, name));
        }
    }

    private void lookUpSensor(Class<? extends HardwareDevice> type, String kind, Object[] args, DeviceSearch search) {
        search.find(() -> nameOfSensor(type, kind, (String) args[0]));
    }
}
