package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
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
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

/** Finds devices in the robot configuration, or explains what is wrong in words that a team can act on. */
final class Configuration {
    private final HardwareMap map;

    Configuration(HardwareMap map) {
        this.map = map;
    }

    /** @param kind what a team calls it, such as "motor" */
    <T extends HardwareDevice> T find(Class<T> type, String kind, String name) {
        T device = map.tryGet(type, name);
        if (device == null) throw missing(type, kind, name);
        return device;
    }

    private MissingDevices missing(Class<? extends HardwareDevice> type, String kind, String name) {
        return new MissingDevices(kind, name, map.getAllNames(type), typeOf(name));
    }

    /** What the robot configuration has under a name, such as "Servo", or null. */
    private String typeOf(String name) {
        for (HardwareDevice each : map.unsafeIterable()) { // unlike all other ways, this one doesn't start each sensor
            if (map.getNamesOf(each).contains(name.trim())) return each.getDeviceName();
        }
        return null;
    }

    /**
     * Stands in front of simulated hardware, and looks up every name that a robot asks it for. Nothing in the configuration is started for that.
     *
     * @param search hears what is missing
     */
    RobotHardware lookUpFor(RobotHardware simulated, DeviceSearch search) {
        return (RobotHardware) Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[] {RobotHardware.class}, (self, method, args) -> {
            if (method.getName().equals("equals")) return self == args[0];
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
            case "crServo":
                lookUp(CRServo.class, "continuous servo", args, search);
                return;
            case "pinpoint":
                lookUp(GoBildaPinpointDriver.class, "goBILDA Pinpoint", args, search);
                return;
            case "otos":
                lookUp(SparkFunOTOS.class, "SparkFun OTOS", args, search);
                return;
            case "webcam":
                lookUp(WebcamName.class, "webcam", args, search);
                return;
            case "limelight":
                lookUp(Limelight3A.class, "Limelight", args, search);
                return;
            default:
        }
    }

    /** @param args the names are among them, one by one or as an array */
    private void lookUp(Class<? extends HardwareDevice> type, String kind, Object[] args, DeviceSearch search) {
        for (Object each : args) {
            String[] names = each instanceof String[] ? (String[]) each : each instanceof String ? new String[] {(String) each} : new String[0];
            for (String name : names) {
                search.in(() -> {
                    if (!map.getAllNames(type).contains(name.trim())) throw missing(type, kind, name);
                });
            }
        }
    }
}
