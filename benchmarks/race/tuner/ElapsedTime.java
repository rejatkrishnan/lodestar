package org.firstinspires.ftc.teamcode.race.tuner;

/** Takes the place of the FTC class with the same name, and goes by {@link Time}. */
class ElapsedTime {
    private double began = Time.clock.seconds();

    void reset() {
        began = Time.clock.seconds();
    }

    double seconds() {
        return Time.clock.seconds() - began;
    }

    double milliseconds() {
        return seconds() * 1000;
    }
}
