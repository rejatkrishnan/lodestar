package com.pedropathing.tuning.autotune;

import com.pedropathing.utils.SimTime;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** Stand-in for Pedro Pathing's class: one step of a tuning procedure. */
public abstract class TuningOpMode<T> {
    public final String name;
    protected final HardwareMap hardwareMap = new HardwareMap();
    private double began;

    protected TuningOpMode(String name, String description, boolean moves) {
        this.name = name;
    }

    protected abstract T runTuningOpMode() throws InterruptedException;

    protected void waitForStart() {}

    protected boolean isStopRequested() {
        return SimTime.clock.seconds() - began > 120;
    }

    T go() throws InterruptedException {
        began = SimTime.clock.seconds();
        return runTuningOpMode();
    }
}
