package io.github.rejatkrishnan.lodestar.sim;

import io.github.rejatkrishnan.lodestar.hardware.Hub;
import io.github.rejatkrishnan.lodestar.hardware.HubEncoder;
import io.github.rejatkrishnan.lodestar.hardware.HubMotor;
import io.github.rejatkrishnan.lodestar.hardware.HubServo;
import io.github.rejatkrishnan.lodestar.hardware.PortEncoder;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.function.DoubleSupplier;

/**
 * The second hub of a simulated robot. Say before INIT what is plugged into it. Then take off one of its cables while the robot runs, and
 * see what happens.
 *
 * <pre>{@code
 * hardware.expansionHub.plugIn("lift", "claw");
 * ...
 * hardware.expansionHub.losePower(0.5);
 * }</pre>
 */
public final class SimHub implements Hub.Link {
    /** The FTC SDK sends a command once more after so many seconds without an answer, and gives up after so many. */
    private static final double REPEATS = 0.1, GIVES_UP = 0.25;

    /** Seconds until a hub has answered. */
    private static final double ANSWERS = 0.002;

    /** A hub that hears nothing for so many seconds switches its motors and servos off. */
    private static final double FAILS_SAFE = 2.5;

    /** Whatever is at the other end of a cable from the hub. */
    interface Device {
        /** Gives it a power, or a position. */
        void give(double value);

        /** Gives it nothing at all from now on. A motor coasts then, and a servo is limp. */
        void letGo();

        default void setReversed(boolean reversed) {}

        default void setBrake(boolean brake) {}

        default double amps() {
            return 0;
        }

        default boolean countsDown() {
            return false;
        }

        default double topTicksPerSecond() {
            return 0;
        }
    }

    /** A cable for a motor or a servo. It stays plugged in from one program to the next. */
    private final class Plug implements Hub.Motor {
        private Device device;
        private boolean on;

        @Override
        public void tell(double value) {
            send(() -> {
                on = true;
                device.give(value);
            });
        }

        /** The FTC SDK says yes when it does not know. */
        @Override
        public boolean isOn() {
            return !send(() -> {}) || on;
        }

        @Override
        public void setReversed(boolean reversed) {
            device.setReversed(reversed);
        }

        @Override
        public void setBrake(boolean brake) {
            send(() -> device.setBrake(brake));
        }

        @Override
        public boolean countsDown() {
            return device.countsDown();
        }

        @Override
        public double amps() {
            return send(() -> {}) ? device.amps() : 0;
        }

        @Override
        public double topTicksPerSecond() {
            return device.topTicksPerSecond();
        }

        void switchOff() {
            if (on) device.letGo();
            on = false;
        }
    }

    private final SimHardware world;
    private final Set<String> names = new HashSet<>();
    private final Map<String, Plug> plugs = new HashMap<>();
    private final List<String> ports = new ArrayList<>(); // whose encoder is at each of them
    private final DoubleSupplier[] encoders = new DoubleSupplier[4], rates = new DoubleSupplier[4];
    private final double[] zero = new double[4], counts = new double[4], speeds = new double[4];
    private final boolean[] marks = new boolean[4];

    /** False for a hub that does not keep the mark by which Lodestar later sees for certain whether the hub was without power. */
    public boolean keepsMarks = true;

    private Hub hub; // as this program knows it
    private boolean inUse;
    private double cableOffUntil, powerOffUntil, heardAt;
    private double busyBefore, busyAfter;
    private boolean powered = true;
    private double answersAt; // the FTC SDK does not wait for any answer before that

    SimHub(SimHardware world) {
        this.world = world;
    }

    /** These motors, encoders, servos and sensors are plugged into this hub, by their names in the robot configuration. */
    public void plugIn(String... devices) {
        names.addAll(Arrays.asList(devices));
    }

    /** Takes off the cable that connects it to the Control Hub, for so many seconds. */
    public void loseCable(double seconds) {
        cableOffUntil = world.sim.seconds() + seconds;
    }

    /** Takes its power away for so many seconds. That includes the time until it is ready again. */
    public void losePower(double seconds) {
        powerOffUntil = world.sim.seconds() + seconds;
    }

    /**
     * Something else keeps the robot's app busy when it asks this hub for its encoders the next time: for so many seconds before the hub
     * looks at them, and for so many after that. The world goes on meanwhile.
     */
    public void holdUp(double before, double after) {
        busyBefore = before;
        busyAfter = after;
    }

    boolean has(String name) {
        return names.contains(name);
    }

    /** False while one of its cables is off. */
    boolean isConnected() {
        return world.sim.seconds() >= Math.max(cableOffUntil, powerOffUntil);
    }

    // ---- What a program sees ------------------------------------------------------------------------------

    /** The hub, without anything that an earlier program has done with it. */
    Hub hub() {
        if (hub == null || inUse) hub = new Hub(this, true, world.sim);
        inUse = false;
        return hub;
    }

    @Override
    public String name() {
        return "Expansion Hub 2";
    }

    /** What this program has plugged into it, or nothing. */
    List<Hub> inUse() {
        return hub == null || inUse ? Collections.emptyList() : Collections.singletonList(hub);
    }

    /** The hub if what finds out where the robot is has this name, and is plugged into it. Otherwise null. */
    Hub ofOdometry(String name) {
        if (!has(name)) return null;
        hub().hasOdometry();
        return hub;
    }

    void beginLoop() {
        if (hub != null) hub.beginLoop();
        inUse = true;
    }

    HubMotor motor(String name, Device device, DoubleSupplier encoder, DoubleSupplier rate) {
        return new HubMotor(hub(), port(name, encoder, rate), plug(name, device));
    }

    HubServo servo(String name, Device device) {
        return new HubServo(hub(), plug(name, device));
    }

    private Plug plug(String name, Device device) {
        Plug plug = plugs.computeIfAbsent(name, n -> new Plug());
        plug.device = device;
        return plug;
    }

    /**
     * An encoder that may have nothing to do with the motor at its port.
     *
     * @param ticks for each inch that a wheel rolls, or 1
     */
    HubEncoder encoder(String name, DoubleSupplier encoder, DoubleSupplier rate, double ticks) {
        return new HubEncoder(hub(), port(name, encoder, rate), ticks);
    }

    /** An encoder that belongs to no motor. */
    PortEncoder encoder(String name, DoubleSupplier encoder, DoubleSupplier rate) {
        return new PortEncoder(hub(), port(name, encoder, rate));
    }

    private int port(String name, DoubleSupplier encoder, DoubleSupplier rate) {
        int port = ports.indexOf(name);
        if (port < 0) {
            port = ports.size();
            if (port == 4) throw new IllegalArgumentException("A hub has only four ports for encoders.");
            ports.add(name);
        }
        encoders[port] = encoder;
        rates[port] = rate;
        return port;
    }

    /** False if a sensor at this hub can't be read. */
    boolean reaches() {
        double now = world.sim.seconds();
        boolean reached = send(() -> {});
        if (hub != null) hub.heard(now);
        return reached;
    }

    /** Sends it a command, and waits for the answer while the world goes on. False if there was none in time. */
    private boolean send(Runnable whatItDoes) {
        double now = world.sim.seconds();
        if (now < answersAt) {
            // The SDK does send it, but does not wait. If it gets there, the answer shows that the hub is back.
            if (isConnected()) {
                whatItDoes.run();
                answersAt = Math.min(answersAt, now + ANSWERS);
            }
            return false;
        }
        for (double waited = 0; !isConnected(); waited += REPEATS) {
            boolean last = waited + REPEATS > GIVES_UP;
            world.advance(last ? GIVES_UP - waited : REPEATS);
            if (last) {
                answersAt = Double.MAX_VALUE;
                return false;
            }
        }
        whatItDoes.run();
        return true;
    }

    @Override
    public boolean read() {
        double before = busyBefore, after = busyAfter;
        busyBefore = busyAfter = 0;
        if (before > 0) world.advance(before);
        boolean answered = send(() -> {
            for (int i = 0; i < ports.size(); i++) {
                counts[i] = encoders[i].getAsDouble() - zero[i];
                speeds[i] = (short) (20 * Math.round(rates[i].getAsDouble() / 20)); // a real one sends no more than 16 bits, either
            }
        });
        if (after > 0) world.advance(after);
        return answered;
    }

    @Override
    public double count(int port) {
        return counts[port];
    }

    @Override
    public double speed(int port) {
        return speeds[port];
    }

    @Override
    public boolean answers() {
        return world.sim.seconds() >= answersAt;
    }

    @Override
    public void forget() {}

    @Override
    public void mark(int port) {
        send(() -> marks[port] = keepsMarks);
    }

    @Override
    public boolean isMarked(int port) {
        return send(() -> {}) && marks[port];
    }

    // ---- What really happens ------------------------------------------------------------------------------

    /** The world has moved on a little. */
    void step() {
        double now = world.sim.seconds();
        boolean hasPower = now >= powerOffUntil;
        if (!hasPower) switchOff();
        if (!powered && hasPower) {
            for (int i = 0; i < ports.size(); i++) zero[i] = encoders[i].getAsDouble();
            for (Plug each : plugs.values()) each.device.setBrake(false); // it no longer knows about that
            Arrays.fill(marks, false);
            world.sensorsStartAgain(names);
        }
        powered = hasPower;
        if (isConnected()) heardAt = now; // the FTC SDK says something to it every two seconds, whatever the program does
        else if (now - heardAt > FAILS_SAFE) switchOff();
    }

    private void switchOff() {
        for (Plug each : plugs.values()) each.switchOff();
    }
}
