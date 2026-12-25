package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.hardware.lynx.LynxController;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotorControllerEx;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.hardware.Hub;
import java.util.LinkedHashSet;
import java.util.Set;

/** A REV hub: the Control Hub, an Expansion Hub or a Servo Hub. */
final class FtcHub implements Hub.Link {
    /**
     * The mark is where a motor should go to in RUN_TO_POSITION. A hub keeps that until it has no power, and Lodestar never uses it. Nobody
     * else will choose this number.
     */
    private static final int MARK = 1_620_317_954;

    /** What Lodestar knows about it. */
    final Hub hub;

    private final String name;
    private final LynxModule module; // or null if the FTC SDK does not say which hub it is
    private final Set<HardwareDevice> controllers = new LinkedHashSet<>(); // of its motors and its servos
    private DcMotorControllerEx motors;
    private LynxModule.BulkData data;

    /** @param names of the hub in the robot configuration */
    FtcHub(LynxModule module, Set<String> names, Clock clock) {
        this.module = module;
        String first = names.isEmpty() ? "Control Hub" : names.iterator().next();
        name = first.startsWith("Control Hub") ? "The " + first : first;
        if (module != null) module.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        hub = new Hub(this, module != null && !module.isParent(), clock);
    }

    /** Whether this is the controller of its motors or its servos, or a sensor on one of its I2C ports. */
    boolean has(HardwareDevice device) {
        if (controllers.contains(device)) return true;
        if (module == null || device.getConnectionInfo() == null) return false;
        String its = module.getConnectionInfo(), where = device.getConnectionInfo();
        return where.equals(its) || where.startsWith(its + ";"); // then comes the port
    }

    void add(HardwareDevice controller) {
        controllers.add(controller);
        if (controller instanceof DcMotorControllerEx) motors = (DcMotorControllerEx) controller;
    }

    void beginLoop() {
        if (module != null) module.clearBulkCache(); // for what the team's own code reads
        hub.beginLoop();
    }

    @Override
    public String name() {
        return name;
    }

    @Override
    public boolean read() {
        if (module == null) return true;
        data = module.getBulkData();
        return !data.isFake();
    }

    @Override
    public double count(int port) {
        if (data != null) return data.getMotorCurrentPosition(port);
        return motors == null ? 0 : motors.getMotorCurrentPosition(port);
    }

    @Override
    public double speed(int port) {
        if (data != null) return data.getMotorVelocity(port);
        return motors == null ? 0 : motors.getMotorVelocity(port);
    }

    @Override
    public boolean answers() {
        return module == null || !module.isNotResponding();
    }

    @Override
    public void mark(int port) {
        if (motors != null) motors.setMotorTargetPosition(port, MARK);
    }

    @Override
    public boolean isMarked(int port) {
        return motors != null && motors.getMotorTargetPosition(port) == MARK;
    }

    @Override
    public void forget() {
        for (HardwareDevice each : controllers) {
            if (each instanceof LynxController) ((LynxController) each).forgetLastKnown();
        }
    }
}
