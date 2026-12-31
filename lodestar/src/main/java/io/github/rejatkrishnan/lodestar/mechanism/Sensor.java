package io.github.rejatkrishnan.lodestar.mechanism;

import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.dashboard.Panel;
import io.github.rejatkrishnan.lodestar.dashboard.View;
import io.github.rejatkrishnan.lodestar.hardware.Devices;
import io.github.rejatkrishnan.lodestar.hardware.SensorIO;
import io.github.rejatkrishnan.lodestar.sim.SimSensor;
import java.util.Locale;

/**
 * A sensor that sees whether something is right in front of it: a beam that a ball breaks, a switch that a lift presses, or a color or distance
 * sensor that something comes close to.
 *
 * <pre>{@code
 * public final Sensor beam = add(new Sensor("beam"));
 *
 * robot.intake.in().until(robot.beam::sees)
 * }</pre>
 *
 * <p>If it counts the balls in the robot, say so with {@link #countsBalls} or {@link #atBall}.
 */
public final class Sensor extends Mechanism {
    /** One that takes time is read every so many seconds while somebody asks, and otherwise only every so many. */
    private static final double OFTEN = 0.05, SELDOM = 0.5;

    private boolean reversed, measures;
    private double near = 2;
    private int ball = NONE;
    private SensorIO sensor;
    private Clock clock;
    private double inches = Double.POSITIVE_INFINITY, readAt = Double.NEGATIVE_INFINITY;
    private String wrong; // what the robot has noticed about it, after its name, or null

    /** It has nothing to do with balls, or each ball passes it. Otherwise it is the number of the ball that covers it. */
    private static final int NONE = -1, EACH = 0;

    /** @param deviceName the name from the robot configuration */
    public Sensor(String deviceName) {
        super(deviceName);
    }

    /** Use this if it says that it sees something when there is nothing, and the other way around. */
    public Sensor reversed() {
        reversed = !reversed;
        return this;
    }

    public boolean isReversed() {
        return reversed;
    }

    /** For one that measures how far away something is: it sees what is no further away than this. Without that, it is 2 inches. */
    public Sensor near(double inches) {
        near = inches;
        measures = true;
        return this;
    }

    /** Whether it measures how far away something is, going by Robot.java. */
    public boolean measures() {
        return measures;
    }

    /**
     * Each ball passes it on its way into the robot, for example because it sits right behind the intake. So the robot knows how many it has. This is
     * for a break beam. A sensor that measures how far away something is does that too seldom.
     */
    public Sensor countsBalls() {
        ball = EACH;
        return this;
    }

    /**
     * A ball that lies in the robot covers it. With {@code atBall(4)}, that is the fourth one, so the robot is full then. Use one sensor for the last
     * ball, or one for each.
     *
     * @param number 1 is the ball that is launched first
     */
    public Sensor atBall(int number) {
        if (number < 1) throw new IllegalArgumentException(name() + ".atBall(" + number + "): the first ball is number 1.");
        ball = number;
        return this;
    }

    /** The number of the ball that covers it, 0 if each ball passes it, or -1 if it has nothing to do with balls. */
    public int ball() {
        return ball;
    }

    /** Whether it can't count the balls that pass it, because it measures too seldom. */
    public boolean isTooSlow() {
        return ball == EACH && (measures || sensor != null && sensor.takesTime());
    }

    /** For internal use: what the robot has noticed about it, as the rest of a sentence that begins with its name, or null. */
    public void seems(String wrong) {
        this.wrong = wrong;
    }

    @Override
    public String problem() {
        if (isTooSlow()) {
            return name() + " is too slow for .countsBalls(), because it only measures 10 to 30 times a second. Use a break beam for that, or let a"
                    + " ball lie in front of it and write .atBall(4).";
        }
        return wrong == null ? super.problem() : name() + wrong;
    }

    /** Whether something is there. */
    public boolean sees() {
        return inches() <= near != reversed;
    }

    /** How many inches away it is, or infinity if there is nothing. A sensor that only says yes or no says 0 for yes. */
    public double inches() {
        if (sensor != null && sensor.takesTime() && clock.seconds() - readAt > OFTEN) read();
        return inches;
    }

    private void read() {
        readAt = clock.seconds();
        inches = sensor.inches();
    }

    /** Somebody holds something in front of it, and takes it away again. */
    @Override
    protected String check(TuningConsole console) {
        String title = name().toUpperCase(Locale.US);
        boolean first = sees(), changed = false;
        while (true) {
            boolean covered = sees();
            if (covered != first) changed = true;
            else if (changed) return "sees what is in front of it";
            TuningConsole.Keys k = console.loop(title, "", covered ? "Take away what it sees. If it is a switch, let go of it."
                    : "Hold something in front of it. If it is a switch, press it.", "", "It " + status() + ".", "",
                    "A: it always says the same", "B: leave this out");
            if (k.no) throw new TuningConsole.Skipped();
            if (k.yes) {
                throw new TuningConsole.Problem(name() + " always " + (covered ? "sees something" : "sees nothing") + ". Check its cable, and"
                        + " that it is plugged into the port of its name.");
            }
        }
    }

    @Override
    protected void connect(Devices devices) {
        clock = devices.clock();
        sensor = devices.sensor(name());
        read();
    }

    @Override
    protected void update(double dt) {
        if (!sensor.takesTime() || clock.seconds() - readAt > SELDOM) read();
    }

    /** The same as {@link #sees}, but it doesn't ask the sensor for that. If that takes time, the answer may be half a second old. */
    public boolean saw() {
        return inches <= near != reversed;
    }

    @Override
    protected void panel(Panel panel) {
        if (sensor != null && sensor.takesTime()) {
            panel.number("Near", "Inches. It sees what is no further away than this", 0, Math.max(12, 2 * near), () -> near, v -> near = v);
        }
        if (!(sensor instanceof SimSensor)) return;
        // On a real robot, a hand does that.
        panel.button("Cover", () -> command("covered", () -> ((SimSensor) sensor).covered = true));
        panel.button("Uncover", () -> command("uncovered", () -> ((SimSensor) sensor).covered = false));
    }

    @Override
    protected void view(View view) {
        view.kind = "sensor";
        view.value = saw() ? 1 : 0;
        view.text = status();
    }

    @Override
    public String status() {
        String what = saw() ? "sees something" : "sees nothing";
        return sensor == null || !sensor.takesTime() || inches > 100 ? what : String.format(Locale.US, "%s, %.1f inches away", what, inches);
    }
}
