package io.github.rejatkrishnan.lodestar.sim;

import io.github.rejatkrishnan.lodestar.hardware.SensorIO;

/** A simulated sensor. It sees what somebody puts in front of it. */
public final class SimSensor implements SensorIO {
    /** How many inches away that is, or infinity if there is nothing. */
    public double inches = Double.POSITIVE_INFINITY;

    /** Somebody holds a hand right in front of it, whatever else is there. The button on the page does that. */
    public volatile boolean covered;

    /** It says that it sees something when there is nothing, and the other way around. */
    public boolean backward;

    /** Its cable is loose. Then a hub reads the same as if there were nothing in front of a usual one. */
    public boolean unplugged;

    /** Whether each reading takes some milliseconds, as on an I2C port. And how often somebody has read it. */
    public boolean takesTime;
    public int readings;

    /** Something is right in front of it, or not. */
    public void sees(boolean something) {
        inches = something ? 0 : Double.POSITIVE_INFINITY;
    }

    @Override
    public double inches() {
        readings++;
        if (unplugged) return Double.POSITIVE_INFINITY;
        double its = covered ? 0 : inches;
        return !backward ? its : its < Double.POSITIVE_INFINITY ? Double.POSITIVE_INFINITY : 0;
    }

    @Override
    public boolean takesTime() {
        return takesTime;
    }
}
