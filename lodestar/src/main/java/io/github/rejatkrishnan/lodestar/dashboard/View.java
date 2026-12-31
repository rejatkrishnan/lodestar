package io.github.rejatkrishnan.lodestar.dashboard;

/** How the dashboard draws a mechanism right now. Fill in the parts that apply. */
public final class View {
    /** "wheel", "roller", "lift", "arm", "turret", "servo", "sensor" or "text". */
    public String kind = "text";

    public double value;
    public double goal = Double.NaN;
    public double low = 0, high = 1;

    /** Motor power, from -1 to 1. */
    public double power;

    /** True when it has arrived, or is up to speed. */
    public boolean ready;

    /** A word or two, such as the name of a position. */
    public String text = "";
}
