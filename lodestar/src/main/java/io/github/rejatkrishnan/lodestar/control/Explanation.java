package io.github.rejatkrishnan.lodestar.control;

import io.github.rejatkrishnan.lodestar.localization.DriveWheels;
import java.util.Arrays;

/**
 * One explanation for how the robot moves, and an imaginary robot for which it is true. That robot gets the same commands as the real
 * one. As long as the real one moves like it, the explanation may be right. See {@link WiringCheck}.
 */
final class Explanation {
    enum Kind {
        /**
         * All motors are where they were in Auto Tune, or some of them turn another wheel, or turn theirs the other way round. If the robot
         * goes by the encoders of these motors, some of those may count another wheel.
         */
        MOTORS,

        /**
         * So many cables are mixed up that a robot can't be sure which ones, because it goes by the encoders of these motors. With another
         * mix-up it would look the same, but drive somewhere else.
         */
        MIXED_UP,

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

        /** One motor turns both wheels on a side, so the ports 2 and 3 are the same as 0 and 1. */
        final boolean twoMotors;

        /** The port whose motor does nothing, if the robot has found that out by now, or -1. */
        int dead = -1;

        private final WheelLoads.Push push = new WheelLoads.Push();
        private final double[] accel = new double[3], turns = new double[4], off = new double[4];

        Workshop(DriveModel model, boolean twoMotors) {
            this.model = model;
            this.twoMotors = twoMotors;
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

    /** For the encoder on each port: which wheel it counts, and which way round. This only matters for a robot that goes by them. */
    final int[] counts = {0, 1, 2, 3};
    final double[] counting = {1, 1, 1, 1};

    /** The explanation that says where the cables of all motors are if this one is true. Mostly that is another one. */
    final Explanation cables;

    /** What the odometry makes of its movements, or null if that is right. And what the drivers should hear about that. */
    WrongOdometry odometry;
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
     * and radians to the left. The fourth number is in inches again. For a robot that goes by its drive wheels, it says how much further
     * the front ones have rolled than the back ones. For all others, it is how far a wheel rolls in that turn as the hub's gyro sees it, if
     * somebody has asked, and 0 otherwise.
     *
     * <p>If a robot with plain wheels goes by its drive wheels, the second number says how much further the front right and the back left
     * one have rolled than the other two, because it never goes sideways by itself.
     */
    final double[] goes = new double[4];

    /** How far it has moved ahead and to the left without the odometry noticing it, as it faces now. */
    final double[] missed = new double[2];

    /** How far that is from where the robot should be, and from where the real one is. */
    double apart, off;

    /** For so many seconds, the real robot has moved more like this one than like the one that it should be. */
    double fitsFor;

    private final Workshop shop;
    private final double[] speed = new double[3], place = new double[4], said = new double[4];
    private double turned, leansBack, leansRight;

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
        System.arraycopy(cables.counts, 0, counts, 0, 4);
        System.arraycopy(cables.counting, 0, counting, 0, 4);
    }

    /** Its odometry takes the encoders for those of the wheels that they count if {@code now} is true. */
    void takenFor(Explanation now, DriveWheels wheels) {
        boolean right = Arrays.equals(counts, now.counts) && Arrays.equals(counting, now.counting);
        odometry = right ? null : new WrongOdometry(wheels, counts, counting, now.counts);
    }

    // ---- The imaginary robot --------------------------------------------------------------------------------

    /** Lets it get faster by this share of what is missing until its odometry says the same as the real one. */
    void follow(double[] real, double share) {
        if (kind == Kind.HELD) return;
        double[] off = shop.off;
        sees(speed, off);
        for (int i = 0; i < 4; i++) off[i] = real[i] - off[i];
        if (odometry != null) odometry.means(off, off);
        for (int i = 0; i < 3; i++) speed[i] += share * off[i];
        if (shop.model.plain) speed[1] = 0;
    }

    /** From here on it counts how far it goes. */
    void beginHere() {
        Arrays.fill(place, 0);
        turned = fitsFor = 0;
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
            if (turns[i] != 0) continue;
            dead = wheel[i];
            wheels[dead] = Double.NaN; // one of two motors stops both wheels on its side
        }
        boolean plain = shop.model.plain;
        if (plain) speed[1] = 0;
        WheelSolver.push(shop.model, wheels, volts, speed[0], speed[1], speed[2], dead, shop.push);
        shop.loads.act(shop.push, leansBack, leansRight, shop.loads.uneven, accel);
        leansBack = WheelLoads.leans(leansBack, accel[0], seconds);
        leansRight = WheelLoads.leans(leansRight, plain ? speed[0] * speed[2] : accel[1], seconds);
        // Plain wheels take the speed of the robot along into a bend, and mecanum wheels don't.
        double ahead = accel[0] + turning * speed[1], left = plain ? 0 : accel[1] - turning * speed[0];
        speed[0] += ahead * seconds;
        speed[1] += left * seconds;
        speed[2] += accel[2] * seconds;
        turned += speed[2] * seconds;
    }

    /** What its odometry says about a movement. */
    private void sees(double[] moves, double[] out) {
        if (odometry != null) {
            odometry.sees(moves, out);
        } else {
            System.arraycopy(moves, 0, out, 0, 3);
            out[3] = 0;
        }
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
        return turned;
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
        for (int i = 2; i < 4; i++) place[i] = keeps * place[i] + speed[i] * seconds;
    }

    static void soon(double[] place, double[] speed, double[] out) {
        for (int i = 0; i < 4; i++) out[i] = place[i] + SOON * speed[i];
    }

    // ---- Distances ------------------------------------------------------------------------------------------

    static double dot(double[] a, double[] b) {
        return a[0] * b[0] + a[1] * b[1] + ARM * ARM * a[2] * b[2] + a[3] * b[3];
    }

    static double size(double[] a) {
        return Math.sqrt(dot(a, a));
    }

    static double distance(double[] a, double[] b) {
        double x = a[0] - b[0], y = a[1] - b[1], w = ARM * (a[2] - b[2]), more = a[3] - b[3];
        return Math.sqrt(x * x + y * y + w * w + more * more);
    }

    // ---- The motors -----------------------------------------------------------------------------------------

    /** What all explanations of this robot have in common. */
    Workshop shop() {
        return shop;
    }

    /** True if each motor turns the wheel that it turned in Auto Tune, and the same way round, and if its encoder counts that one. */
    boolean isUsual() {
        for (int i = 0; i < 4; i++) if (wheel[i] != i || turns[i] != 1 || counts[i] != i || counting[i] != 1) return false;
        return true;
    }

    /** The port of the encoder of each wheel. */
    int[] encoders() {
        int[] ports = new int[4];
        for (int i = 0; i < 4; i++) ports[counts[i]] = i;
        return ports;
    }

    /** The port of the motor that turns this wheel. */
    int port(int itsWheel) {
        for (int i = 0; i < 4; i++) if (wheel[i] == itsWheel) return i;
        return itsWheel;
    }

    /** The wheel whose motor does nothing, or -1. */
    int deadWheel() {
        for (int i = 0; i < 4; i++) if (turns[i] == 0) return wheel[i];
        return -1;
    }

    /** True if all motors have the same cables as in the other one, but the one of this wheel turns the other way round. */
    boolean turnsBack(int itsWheel, Explanation than) {
        int port = port(itsWheel);
        return kind == Kind.MOTORS && Arrays.equals(wheel, than.wheel) && turns[port] == -than.turns[port];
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
            case MIXED_UP: case ODOMETRY: return kind;
            case STUCK: return this;
            default: return cables;
        }
    }

    @Override
    public String toString() {
        return name;
    }
}
