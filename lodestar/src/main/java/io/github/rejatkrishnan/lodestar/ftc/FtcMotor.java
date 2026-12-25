package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import io.github.rejatkrishnan.lodestar.hardware.MotorIO;
import java.util.function.IntSupplier;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/** A motor on a REV hub. Writing to one takes over a millisecond, so changes too small to matter wait. */
final class FtcMotor implements MotorIO {
    private static final double SMALLEST_CHANGE = 0.005;

    private final DcMotorEx motor;
    private final HubRead hub;
    private final IntSupplier encoder;
    private double sent = Double.NaN;
    private double ticks, readAt;
    private int zeros;

    FtcMotor(DcMotorEx motor, HubRead hub) {
        this.motor = motor;
        this.hub = hub;
        encoder = motor::getCurrentPosition;
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    @Override
    public void setPower(double power) {
        double p = Double.isNaN(power) ? 0 : Math.max(-1, Math.min(1, power));
        boolean stops = p == 0 && sent != 0;
        boolean full = Math.abs(p) == 1 && p != sent;
        if (!stops && !full && Math.abs(p - sent) < SMALLEST_CHANGE) return;
        motor.setPower(p);
        sent = p;
    }

    @Override
    public void setReversed(boolean reversed) {
        motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        sent = Double.NaN;
    }

    @Override
    public void setBrake(boolean brake) {
        motor.setZeroPowerBehavior(
                brake ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT);
    }

    /** When a hub cannot be read, the SDK hands over a zero. A sudden zero is only believed when it stays. */
    @Override
    public double ticks() {
        double now = hub.read(encoder);
        if (now == 0 && Math.abs(ticks) > 20 && zeros++ < 10) return ticks;
        zeros = 0;
        ticks = now;
        readAt = hub.at();
        return now;
    }

    @Override
    public double readAt() {
        return readAt;
    }

    @Override
    public boolean readOnTime() {
        return hub.onTime();
    }

    @Override
    public double ticksPerSecond() {
        return motor.getVelocity();
    }

    @Override
    public double amps() {
        return motor.getCurrent(CurrentUnit.AMPS);
    }

    /** The robot's configuration says what kind of motor it is. */
    @Override
    public double topTicksPerSecond() {
        double top = motor.getMotorType().getAchieveableMaxTicksPerSecond();
        return top > 100 && top < 10000 ? top : MotorIO.super.topTicksPerSecond();
    }
}
