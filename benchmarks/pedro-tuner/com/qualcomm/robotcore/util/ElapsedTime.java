package com.qualcomm.robotcore.util;

import com.pedropathing.utils.SimTime;

/** Stand-in for the FTC class, on simulated time. */
public class ElapsedTime {
    private double began = SimTime.clock.seconds();

    public void reset() {
        began = SimTime.clock.seconds();
    }

    public double seconds() {
        return SimTime.clock.seconds() - began;
    }

    public double milliseconds() {
        return seconds() * 1000;
    }
}
