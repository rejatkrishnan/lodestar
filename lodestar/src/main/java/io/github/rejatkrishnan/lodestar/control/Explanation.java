package io.github.rejatkrishnan.lodestar.control;

import java.util.Arrays;

/**
 * One explanation for how the robot moves, and an imaginary robot for which it is true. That robot gets the same commands as the real
 * one. As long as the real one moves like it, the explanation may be right. See {@link WiringCheck}.
 */
final class Explanation {
    enum Kind {
        /** All motors are where they were in Auto Tune, or some of them turn another wheel, or turn theirs the other way round. */
        MOTORS,

        /** A motor does nothing. */
        DEAD,

        /** Something holds the robot. */
        HELD,

        /** The odometry counts something else than it did in Auto Tune. */
        ODOMETRY,

        /** An odometry wheel does not roll along with the robot. */
        STUCK,

        /** The same, but the odometry can make up for that itself. */
        STUCK_BUT_KNOWN
    }

    /** What all imaginary robots have in common. The arrays only hold something for a moment. */
    static final class Workshop {
        final DriveModel model;
        final WheelLoads loads;

        /** The port whose motor does nothing, if the robot has found that out by now, or -1. */
        int dead = -1;

        private final WheelLoads.Push push = new WheelLoads.Push();
        private final double[] accel = new double[3], turns = new double[4], off = new double[3];

        Workshop(DriveModel model) {
            this.model = model;
            loads = new WheelLoads(model);
        }
    }

    /** An imaginary robot drives in steps of so many seconds at most. */
    static final double STEP = 0.012;

    /** So many seconds ahead it looks. A robot that is fast in the wrong direction gives itself away before it has got far. */
    private static final double SOON = 0.05;

    /** So many inches a wheel is from the middle of a usual robot. That makes turns and distances comparable. */
    static final double ARM = 8;

    final Kind kind;
    final String name;

    /** How many points speak against it from the start, because it happens less often than others. */
    final double unlikely;

    /** For the motor on each port: which wheel it turns, and which way round. 1 is the same as in Auto Tune, and 0 not at all. */
    final int[] wheel = {0, 1, 2, 3};
    final double[] turns = {1, 1, 1, 1};

    /** The explanation that says where the cables of all motors are if this one is true. Mostly that is another one. */
    final Explanation cables;

    /** What the odometry makes of its movements, or null if that is right. And what the drivers should hear about that. */
    final WrongOdometry odometry;
    final String says;

    /** False once the robot has moved in another way than this one would. And whether that was so before the last test. */
    boolean possible = true, wasOut;

    /** True once it can't have been so all the time. It may still be so by now if it is something that can happen on the way. */
    boolean notAlways;

    /** How many points speak against it by now. And how many of them don't go away if something has held the robot. */
    double against, misses;

    /** How firmly something would have held the robot during the last push: 0 for not at all, and 1 if it did not move. */
    double held;

    /**
     * Where its odometry will soon see it if it goes on like this, counted from a while ago: inches ahead and to the left, as it faces now,
     * and radians to the left. The fourth number is that turn as the hub's gyro sees it, if somebody has asked, and 0 otherwise.
     */
    final double[] goes = new double[4];

    /** How far it has moved ahead and to the left without the odometry noticing it, as it faces now. */
    final double[] missed = new double[2];

    /** How far that is from where the robot should be, and from where the real one is. */
    double apart, off;

    private final Workshop shop;
    private final double[] speed = new double[3], place = new double[4], said = new double[3];
    private double leansBack, leansRight;

    Explanation(Workshop shop, Kind kind, String name, double unlikely) {
        this.shop = shop;
        this.kind = kind;
        this.name = name;
        this.unlikely = unlikely;
        cables = this;
        odometry = null;
        says = null;
    }

    /** The motors have these cables, but something else is wrong. */
    Explanation(Explanation cables, Kind kind, String name, double unlikely, WrongOdometry odometry, String says) {
        this.cables = cables;
        this.kind = kind;
        this.name = name;
        this.unlikely = unlikely;
        this.odometry = odometry;
        this.says = says;
        shop = cables.shop;
        System.arraycopy(cables.wheel, 0, wheel, 0, 4);
        System.arraycopy(cables.turns, 0, turns, 0, 4);
    }

    // ---- The imaginary robot --------------------------------------------------------------------------------

    /** Lets it get faster by this share of what is missing until its odometry says the same as the real one. */
    void follow(double[] real, double share) {
        if (kind == Kind.HELD) return;
        double[] off = shop.off;
        sees(speed, off);
        for (int i = 0; i < 3; i++) off[i] = real[i] - off[i];
        if (odometry != null) odometry.means(off, off);
        for (int i = 0; i < 3; i++) speed[i] += share * off[i];
    }

    /** From here on it counts how far it goes. */
    void beginHere() {
        Arrays.fill(place, 0);
    }

    /** It stands still. */
    void rest() {
        Arrays.fill(speed, 0);
        leansBack = leansRight = 0;
        beginHere();
    }

    /**
     * Drives for a moment.
     *
     * @param ports what the motor on each port gets
     * @param turning how fast the real robot turns, in radians per second
     */
    void drive(double[] ports, double volts, double turning, double seconds) {
        if (kind == Kind.HELD) return;
        double[] wheels = shop.turns, accel = shop.accel;
        int dead = shop.dead < 0 ? -1 : wheel[shop.dead];
        for (int i = 0; i < 4; i++) {
            wheels[wheel[i]] = turns[i] * ports[i];
            if (turns[i] == 0) dead = wheel[i];
        }
        WheelSolver.push(shop.model, wheels, volts, speed[0], speed[1], speed[2], dead, shop.push);
        shop.loads.act(shop.push, leansBack, leansRight, shop.loads.uneven, accel);
        leansBack = WheelLoads.leans(leansBack, accel[0], seconds);
        leansRight = WheelLoads.leans(leansRight, accel[1], seconds);
        double ahead = accel[0] + turning * speed[1], left = accel[1] - turning * speed[0];
        speed[0] += ahead * seconds;
        speed[1] += left * seconds;
        speed[2] += accel[2] * seconds;
        place[3] += speed[2] * seconds;
    }

    /** What its odometry says about a movement. */
    private void sees(double[] moves, double[] out) {
        if (odometry != null) odometry.sees(moves, out);
        else if (moves != out) System.arraycopy(moves, 0, out, 0, 3);
    }

    /**
     * Its odometry looks how far it has got.
     *
     * @param turned how far the real robot has turned meanwhile
     * @param keeps how much of the way until now still counts, from 0 to 1
     */
    void look(double turned, double keeps, double seconds) {
        sees(speed, said);
        go(place, said, turned, keeps, seconds);
        soon(place, said, goes);
        goes[3] = 0;
    }

    /**
     * Counts how far it moves without the real robot noticing it, where that has no odometry wheel that rolls.
     *
     * @param ahead what the real robot believes to do meanwhile, in inches and inches per second
     */
    void misses(double ahead, double left, double turned, double seconds) {
        if (kind != Kind.STUCK) return;
        double x = missed[0] + turned * missed[1], y = missed[1] - turned * missed[0];
        missed[0] = odometry.noForward ? x + (speed[0] - ahead) * seconds : x;
        missed[1] = odometry.noStrafe ? y + (speed[1] - left) * seconds : y;
    }

    /** How far it has turned since {@link #beginHere}, whatever its odometry says. */
    double turned() {
        return place[3];
    }

    /** Somebody has made up for what its odometry did not notice. */
    void missesNothing() {
        Arrays.fill(missed, 0);
    }

    /** From now on it counts what speaks against it. All that may be true gets another chance, but then more points speak against it. */
    void beginTest(double ruledOut, Explanation now) {
        // Something may hold the robot, a motor may die, and a wheel may stop at any time. Cables only change between two programs.
        wasOut = !possible && kind != Kind.HELD && (cables != now || kind == Kind.ODOMETRY);
        possible = true;
        against = unlikely + (wasOut ? ruledOut : 0);
        misses = held = 0;
    }

    /** Moves a place on by a step, as the robot sees it after it has turned. */
    static void go(double[] place, double[] speed, double turned, double keeps, double seconds) {
        double ahead = place[0] + turned * place[1], left = place[1] - turned * place[0];
        place[0] = keeps * ahead + speed[0] * seconds;
        place[1] = keeps * left + speed[1] * seconds;
        place[2] = keeps * place[2] + speed[2] * seconds;
    }

    static void soon(double[] place, double[] speed, double[] out) {
        for (int i = 0; i < 3; i++) out[i] = place[i] + SOON * speed[i];
    }

    // ---- Distances ------------------------------------------------------------------------------------------

    static double dot(double[] a, double[] b) {
        return a[0] * b[0] + a[1] * b[1] + ARM * ARM * (a[2] * b[2] + a[3] * b[3]);
    }

    static double size(double[] a) {
        return Math.sqrt(dot(a, a));
    }

    static double distance(double[] a, double[] b) {
        double x = a[0] - b[0], y = a[1] - b[1], w = ARM * (a[2] - b[2]), g = ARM * (a[3] - b[3]);
        return Math.sqrt(x * x + y * y + w * w + g * g);
    }

    // ---- The motors -----------------------------------------------------------------------------------------

    /** True if each motor turns the wheel that it turned in Auto Tune, and the same way round. */
    boolean isUsual() {
        for (int i = 0; i < 4; i++) if (wheel[i] != i || turns[i] != 1) return false;
        return true;
    }

    /** The port of the motor that turns this wheel. */
    int port(int itsWheel) {
        for (int i = 0; i < 4; i++) if (wheel[i] == itsWheel) return i;
        return itsWheel;
    }

    /** Works out what each port has to get so that the wheels get these powers. */
    void toPorts(double[] wheels, double[] ports) {
        for (int i = 0; i < 4; i++) ports[i] = turns[i] == 1 ? wheels[wheel[i]] : -wheels[wheel[i]];
    }

    /**
     * What the robot has to do if this is true: go on like {@code now}, go by other cables, do without an odometry wheel, or stop. Two
     * explanations that call for the same thing need not be told apart.
     */
    Object callsFor(Explanation now) {
        switch (kind) {
            case HELD: return now;
            case ODOMETRY: return Kind.ODOMETRY;
            case STUCK: return this;
            default: return cables;
        }
    }

    @Override
    public String toString() {
        return name;
    }
}
