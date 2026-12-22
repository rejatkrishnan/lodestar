package io.github.rejatkrishnan.lodestar.mechanism;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.dashboard.Panel;
import io.github.rejatkrishnan.lodestar.dashboard.View;
import io.github.rejatkrishnan.lodestar.hardware.CrServoIO;
import io.github.rejatkrishnan.lodestar.hardware.Devices;
import io.github.rejatkrishnan.lodestar.hardware.MotorIO;

/**
 * An intake, feeder or conveyor: one or more motors or continuous servos that spin in or out.
 *
 * <p>{@link #in()} and {@link #out()} spin until something stops them, and then switch the motor off.
 * Use them with {@code .timeout(seconds)}, {@code .until(condition)} or inside {@code path.with(...)}.
 */
public final class Roller extends Mechanism {
    private final String[] names;
    private boolean servo;
    private boolean reversed;
    private double inPower = 1, outPower = 0.8;
    private MotorIO[] motors = new MotorIO[0];
    private CrServoIO[] servos = new CrServoIO[0];
    private double power;

    /** @param deviceNames names from the robot configuration */
    public Roller(String... deviceNames) {
        super(deviceNames[0]);
        names = deviceNames;
    }

    /** Use this when the roller is a continuous rotation servo and not a motor. */
    public Roller servo() {
        servo = true;
        return this;
    }

    /** Swaps in and out. */
    public Roller reversed() {
        reversed = true;
        return this;
    }

    /** Sets how fast to spin in and out, from 0 to 1. The defaults are 1 and 0.8. */
    public Roller power(double in, double out) {
        inPower = in;
        outPower = out;
        return this;
    }

    @Override
    protected void connect(Devices devices) {
        if (servo) {
            servos = new CrServoIO[names.length];
            for (int i = 0; i < names.length; i++) servos[i] = devices.crServo(names[i]);
        } else {
            motors = new MotorIO[names.length];
            for (int i = 0; i < names.length; i++) {
                motors[i] = devices.motor(names[i]);
                motors[i].setBrake(true);
            }
        }
    }

    /** Spins in until stopped. */
    public Command in() {
        return whileRunning("in", () -> set(inPower), () -> set(0));
    }

    /** Spins out until stopped. */
    public Command out() {
        return whileRunning("out", () -> set(-outPower), () -> set(0));
    }

    /** Spins at any power from -1 to 1 until stopped. */
    public Command spin(double atPower) {
        return whileRunning("spin", () -> set(atPower), () -> set(0));
    }

    /** Sets the power directly, without a command. */
    public void set(double newPower) {
        power = newPower;
        double p = reversed ? -newPower : newPower;
        for (MotorIO m : motors) m.setPower(p);
        for (CrServoIO s : servos) s.setPower(p);
    }

    @Override
    protected void stop() {
        set(0);
    }

    @Override
    protected void panel(Panel panel) {
        panel.number("In power", 0, 1, () -> inPower, v -> inPower = v)
                .number("Out power", 0, 1, () -> outPower, v -> outPower = v)
                .button("In", this::in).button("Out", this::out)
                .button("Stop", () -> command("stop", () -> set(0)));
    }

    @Override
    protected void view(View view) {
        view.kind = "roller";
        view.power = view.value = power;
        view.text = status();
    }

    @Override
    public String status() {
        return power == 0 ? "off" : power > 0 ? "in" : "out";
    }
}
