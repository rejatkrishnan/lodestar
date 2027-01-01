package io.github.rejatkrishnan.lodestar;

import io.github.rejatkrishnan.lodestar.hardware.CrServoIO;
import io.github.rejatkrishnan.lodestar.hardware.ServoIO;
import io.github.rejatkrishnan.lodestar.mechanism.Mechanism;

/** Passes on what a servo should do, and remembers it for the log of the run. */
final class WatchedServo implements ServoIO, CrServoIO {
    /** Its name in the robot configuration, and the mechanism that it belongs to. */
    final String name;
    final Mechanism of;

    /** What it was told last: a position from 0 to 1, or a power if it turns on and on. NaN while nobody tells it anything. */
    double told = Double.NaN;

    private final ServoIO goes; // one of these two is null
    private final CrServoIO turns;

    WatchedServo(String name, Mechanism of, ServoIO goes, CrServoIO turns) {
        this.name = name;
        this.of = of;
        this.goes = goes;
        this.turns = turns;
    }

    @Override
    public void setPosition(double position) {
        if (!Double.isNaN(position)) told = position;
        goes.setPosition(position);
    }

    @Override
    public void setPower(double power) {
        told = Double.isNaN(power) ? 0 : power;
        turns.setPower(power);
    }

    @Override
    public void letGo() {
        told = Double.NaN;
        if (goes != null) goes.letGo();
        else turns.letGo();
    }
}
