package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import io.github.rejatkrishnan.lodestar.hardware.Hub;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Rotation;

/** A motor on a REV hub. */
final class FtcMotor implements Hub.Motor {
    private final DcMotorEx motor;

    FtcMotor(DcMotorEx motor) {
        this.motor = motor;
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    @Override
    public void tell(double power) {
        motor.setPower(power);
    }

    @Override
    public boolean isOn() {
        return motor.isMotorEnabled();
    }

    @Override
    public void setReversed(boolean reversed) {
        motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
    }

    @Override
    public void setBrake(boolean brake) {
        // A hub that was without power may not know the mode any more.
        if (motor.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(
                brake ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT);
    }

    /** The same rule as in the FTC SDK. Some motors turn the other way than most, so for them it is turned around once more. */
    @Override
    public boolean countsDown() {
        boolean turned = motor.getMotorType().getOrientation() == Rotation.CCW;
        return turned != (motor.getDirection() == DcMotorSimple.Direction.REVERSE);
    }

    @Override
    public double amps() {
        return motor.getCurrent(CurrentUnit.AMPS);
    }

    /** The robot's configuration says what kind of motor it is. */
    @Override
    public double topTicksPerSecond() {
        double top = motor.getMotorType().getAchieveableMaxTicksPerSecond();
        return top > 100 && top < 10000 ? top : 2400;
    }
}
