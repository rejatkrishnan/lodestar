package org.firstinspires.ftc.teamcode.race.tuner;

import com.qualcomm.robotcore.hardware.HardwareMap;

/** Takes the place of Pedro Pathing's class with the same name: one step of the tuning. */
public abstract class TuningOpMode<T> {
    /** A step that takes longer than this many seconds has gone wrong. */
    private static final double LONGEST = 120;

    public final String name;
    final HardwareMap hardwareMap = null; // the race brings its own motors and odometry
    private double began;

    TuningOpMode(String name, String description, boolean moves) {
        this.name = name;
    }

    protected abstract T runTuningOpMode() throws InterruptedException;

    void waitForStart() {}

    boolean isStopRequested() {
        return Time.stopped.getAsBoolean() || Time.clock.seconds() - began > LONGEST;
    }

    T go() throws InterruptedException {
        began = Time.clock.seconds();
        return runTuningOpMode();
    }
}
