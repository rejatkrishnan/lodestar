package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

/**
 * The hardwareMap of a real robot, for tests. Its devices only write down what anybody tells or asks them. FIRST's own hardwareMap starts a sensor
 * when somebody asks for it, and looks at the computer that it runs on. That is no robot here, so this one doesn't.
 */
final class RealDevices extends HardwareMap {
    /** What anybody has told or asked them, such as "DcMotorEx.setPower". */
    final List<String> heard = Collections.synchronizedList(new ArrayList<>());

    /** The ones that somebody has asked for by name. */
    final List<String> started = Collections.synchronizedList(new ArrayList<>());

    /** While this is true, FIRST's app keeps everything from the hubs that could move something. */
    BooleanSupplier isLocked = () -> false;

    RealDevices() {
        super(null, null);
    }

    @Override
    public <T> T tryGet(Class<? extends T> type, String name) {
        for (T each : this.<T>getAll(type)) {
            if (!getNamesOf((HardwareDevice) each).contains(name.trim())) continue;
            started.add(name.trim());
            return each;
        }
        return null;
    }

    /** Makes a device. @param answers what it says to some questions, such as "getPortNumber", 3. It may also be a {@code Supplier} */
    <T> T device(Class<T> type, Object... answers) {
        Map<String, Object> says = new HashMap<>();
        says.put("getMotorType", gearbox());
        for (int i = 0; i < answers.length; i += 2) says.put((String) answers[i], answers[i + 1]);
        return type.cast(Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[] {type}, (self, method, args) -> {
            String what = method.getName();
            switch (what) {
                case "equals": return self == args[0];
                case "hashCode": return System.identityHashCode(self);
                case "toString": return "real " + type.getSimpleName();
                default:
            }
            if (!isLocked.getAsBoolean() || !moves(what)) heard.add(type.getSimpleName() + "." + what);
            if (says.get(what) instanceof Supplier) return ((Supplier<?>) says.get(what)).get();
            if (says.containsKey(what)) return says.get(what);
            Class<?> answer = method.getReturnType();
            return answer == boolean.class ? (Object) false : answer == int.class ? (Object) 7 : answer == double.class ? (Object) 7.0 : null;
        }));
    }

    private static boolean moves(String what) {
        return what.startsWith("set") || what.equals("initialize") || what.equals("resetYaw");
    }

    /** Everything it has heard that could have moved something. */
    List<String> moved() {
        List<String> all = new ArrayList<>();
        synchronized (heard) {
            for (String each : heard) if (moves(each.substring(each.indexOf('.') + 1))) all.add(each);
        }
        return all;
    }

    private static MotorConfigurationType gearbox() {
        MotorConfigurationType its = new MotorConfigurationType();
        its.setTicksPerRev(384.5);
        return its;
    }
}
