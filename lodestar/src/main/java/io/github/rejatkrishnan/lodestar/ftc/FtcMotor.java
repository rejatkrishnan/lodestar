package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import io.github.rejatkrishnan.lodestar.hardware.MotorIO;

/** A motor on a REV hub. Writing to one takes over a millisecond, so changes too small to matter wait. */
final class FtcMotor implements MotorIO {
    private static final double SMALLEST_CHANGE = 0.005;

    private final DcMotorEx motor;
    private double sent = Double.NaN;

    FtcMotor(DcMotorEx motor) {
        this.motor = motor;
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    @Override
    public void setPower(double power) {
        double p = Math.max(-1, Math.min(1, power));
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

    @Override
    public double ticks() {
        return motor.getCurrentPosition();
    }

    @Override
    public double ticksPerSecond() {
        return motor.getVelocity();
    }
}
