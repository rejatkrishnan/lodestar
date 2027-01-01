package io.github.rejatkrishnan.lodestar.mechanism;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.command.Newest;
import io.github.rejatkrishnan.lodestar.control.Clock;
import io.github.rejatkrishnan.lodestar.control.MotorDriver;
import io.github.rejatkrishnan.lodestar.dashboard.Panel;
import io.github.rejatkrishnan.lodestar.dashboard.View;
import io.github.rejatkrishnan.lodestar.hardware.DeviceSearch;
import io.github.rejatkrishnan.lodestar.hardware.Devices;
import io.github.rejatkrishnan.lodestar.hardware.EncodedMotor;
import io.github.rejatkrishnan.lodestar.hardware.EncoderIO;
import io.github.rejatkrishnan.lodestar.hardware.MotorIO;
import io.github.rejatkrishnan.lodestar.hardware.ServoMotor;
import io.github.rejatkrishnan.lodestar.sim.SimEncoder;
import io.github.rejatkrishnan.lodestar.sim.SimMotor;
import java.util.Arrays;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;
import java.util.function.DoubleSupplier;

/**
 * A motor that moves something to an exact place and holds it: a lift, an arm or a turret.
 *
 * <pre>{@code
 * public final PositionMotor lift = add(PositionMotor.lift("lift"));
 * ...
 * robot.lift.to(18)     // inches
 * }</pre>
 *
 * <p>Then run "Lodestar 5: Tune Mechanisms". It asks you to move the lift by hand, and measures the
 * rest. Lifts are in inches, with 0 at the bottom. Arms are in degrees, with 0 level and 90 straight up.
 * Turrets are in degrees, with 0 straight ahead and positive to the left.
 *
 * <p>You can also write the numbers yourself with {@link #ticksPerUnit}, {@link #limits}, {@link #speed}
 * and {@link #gravity}. Moves speed up and slow down smoothly instead of slamming.
 */
public final class PositionMotor extends Mechanism {
    /** A stick that rests in the middle often says a little more than 0. */
    private static final double STICK_RESTS = 0.05;

    /** Volts that a load, or somebody who pushes it, may need more than the tuner measured, besides once more its own weight. */
    private static final double LOADS = 2;

    /** Volts that a lift or an arm usually takes just to be held, and at most, when nobody has said how heavy it is. */
    private static final double WEIGHS = 1.5, HEAVY = 4;

    /** Seconds. When it hits something, the last moments say more about that than about its load. */
    private static final double FORGETS = 0.3;

    /** Seconds after which it no longer counts on getting past what blocks it. */
    private static final double GIVES_UP = 1.5;

    /**
     * The same for servos. They draw too much from their hub for that long, and nobody can tell whether it is only their encoder that doesn't count. So
     * they may give up after the first of these if they should be there by now. After the last, they try again with all of their power.
     */
    private static final double SERVOS_MAY = 0.15, SERVOS_GIVE_UP = 0.6, SERVOS_TRY_AGAIN = 2.5;

    /** Volts that it goes on pushing with after that, besides what holds its load. All of its power would soon make the motor too hot. */
    private static final double GOES_ON = 3;

    /**
     * Nobody can measure what a servo draws. So when something seems to block it, that may as well be its encoder, which does not count any more. Then
     * it is pushed back with so many volts, for so many seconds at most, until its encoder shows that. If it shows nothing, nobody knows where it is.
     */
    private static final double ASKS = 6, ANSWERS = 0.15;

    /**
     * When it only leans, it springs back a little, because belts, strings and gears give way: by so many times its tolerance at most, or this share of
     * its range. Servos have been pushed back just before, see {@link #ASKS}, so they may go further. If it goes back even more, its load is too heavy
     * for that.
     */
    private static final double SPRINGS = 5, SPRINGS_SHARE = 0.05, SERVOS_SPRING = 0.1;

    /** Ticks per second of the encoder on most motors, at full speed. */
    private static final double USUAL = 2800;

    /** It surely moves when that alone takes so many volts. */
    private static final double MOVES = 0.8;

    /** Seconds until new power reaches the motor, as long as nobody has measured that well. */
    private static final double LATE = 0.025;

    /** In a check, it goes this share of its range within so many seconds. Where the last program has left it counts for so many seconds. */
    private static final double PART = 0.15, LONGEST = 6, REMEMBERS = 1800;

    /** Seconds in which a servo hears no more than one power. Whoever tells it more only makes the loop slower. */
    private static final double FRAME = 0.018;

    /** After more jumps than this, nobody believes its encoder any more. And so many ticks are more than its trembling. */
    private static final int JUMPS = 10, TREMBLES = 6;

    /**
     * For so many seconds after its encoder has stopped counting, or after somebody has sent it somewhere else, an arm is held about where it should be.
     * Perhaps something has held it both ways, or its servo had no power. So servos give it a short push once in a second, first one way and then the
     * other, which takes it nowhere and shows when the encoder counts again.
     */
    private static final double TRIES = 10, SHORT = 0.1;

    /** For an encoder that says the same after each whole turn, a place beyond the ends is as unlikely as one so many times further away. */
    private static final double BEYOND_ENDS = 10;

    /** Such a place is only out of the question if it is at least so much of a turn away from everywhere where the mechanism could be by now. */
    private static final double CLEARLY = 0.65;

    /** So many turns are about the same angle, after it has gone on for a while without its encoder. */
    private static final double ABOUT = 0.07;

    /** From this power on, most continuous servos turn as fast as they can. */
    private static final double FULL = 0.67;

    /** Units per second that a lift, or anything that turns, may reach if nobody knows what its encoder counts. */
    private static final double LIFTS = 45, TURNS = 400;

    /**
     * Servos that go to a place by themselves: they follow what they are told so many seconds later. If nobody has measured how fast they are, they
     * get so much of their range in a second. And they speed up by so many times their top speed in a second.
     */
    private static final double LAGS = 0.05, USUALLY = 0.8;
    static final double SETS_OFF = 8;

    private final String[] names;
    private final boolean[] opposed;
    private boolean servos; // turn it, and not motors
    private final ServoPlaces places; // where they go, if they do that by themselves
    private double atZero = Double.NaN, atOne = Double.NaN; // the same, as somebody has written it in the code
    private String encoderName; // of one that does not belong to a motor, or null
    private double full = FULL; // the power from which on its servos turn as fast as they can
    private double zero = Double.NaN; // what its encoder says at the place 0, if that always knows how it is turned
    private boolean reversed;
    private double ticksPerUnit, start;
    private double min = -Double.MAX_VALUE, max = Double.MAX_VALUE;
    private double topSpeed = 20, accel = 80;
    private double share = 1; // of the speed that it could have. The two above are what that leaves
    private boolean limitsWritten, speedWritten;
    private double gravity;
    private boolean gravityTurns;
    private String shape;
    private double tolerance = 0.5;
    private double stiffness = -1;

    // How the motor moves it, the volts that hold it against gravity, and how firmly it may be corrected. The tuner measures all of that,
    // and before that it is guessed.
    private boolean tuned;
    private final MotorModel motor = new MotorModel();
    private double kG, tilt, rate;
    private final boolean[] powerFlipped;
    private double power, battery = 12; // sent last, and the voltage then
    private double toldAt = -1; // when that was new for its servos
    private double lastVolts; // sent before its hub did not answer any more

    private Devices devices;
    private MotorIO[] motors = new MotorIO[0];
    private double zeroTicks, position, speed, time, loopTime = 0.015;
    private final MotorObserver motion = new MotorObserver(motor);
    private final MotorDriver driver = new MotorDriver();
    private final MotionPlan plan = new MotionPlan(), ahead = new MotionPlan();
    private double goal, speedAhead;
    private double manual;
    private boolean follows; // something that moves
    private boolean holding, begins, byHand;
    private boolean feels; // its first push is going on, see feel
    private double brakes; // harder than usual, as long as it is too fast because of that push
    private boolean homing; // looking for the end, so nobody knows yet where the limits are
    private boolean held; // something keeps it from following its plan
    private boolean slips; // while it is held, it needs all of its power, or it is pushed back
    private final ShakeWatch shaking = new ShakeWatch();
    private double heldAt, heldSince, heldLast; // where it stands, since when, and when it was still exactly there
    private double triesSince, triedLast; // to get away from there
    private double asksFor, asksSince, asksAt, answeredAt = Double.NaN; // see asks()
    private boolean asks;
    private double sentAt = -1; // when a command has sent it somewhere last
    private double usualLoad; // what motion.unknown has been on its way, without the last moments
    private double extra; // volts learned at rest, for friction or weight that the measurements missed
    private GravityFinder pulls; // what it has learned about its weight and its friction, for the moment when its hub is without power

    /** Where a mechanism was when it was seen last. After that the hub goes on counting, also between two programs. */
    private static final class Seen {
        double position, ticks, at;
        double heavy; // seconds that it takes to get going, see MotorModel
        GravityFinder pulls;
        boolean tuned;
        double doubt;
        double turned; // the ticksPerUnit that turned out to have the wrong sign, or 0
        double fastest; // in ticks per second, or 0 as long as nobody has seen that
    }

    private static final Map<String, Seen> LAST = new HashMap<>();
    private Seen before, seen; // by the last program, and by this one once it has moved the mechanism
    private String misplaced; // what to say when it was not where this program begins with it

    private EncoderWatch encoder;
    private PowerCheck powerCheck; // whether one of several motors has no power
    private boolean silent; // its encoder does not count, so nobody knows where it is
    private boolean blind, wasBlind; // its encoder has stopped counting on the way, so it goes by the model alone
    private double blindTicks; // where the encoder stopped
    private double doubt; // how far off its place may be since then
    private String lost; // what to say about that when it is much
    private double turned; // what ticksPerUnit was before it got the other sign, or 0
    private boolean turnedNow; // this program has seen for itself that it has to be turned around
    private double stoodAt; // the last place that did not come from counting
    private int jumps, believed; // jumps of its encoder so far, see EncoderIO, and how often it has been believed again after that
    private double surelyAt, jumpedTo; // where it was before that, and where it seemed to be right after it
    private boolean jumpedLast; // it has not counted since then
    private double further; // than that, if its cable was off long before it jumped, because its port happened to say the same as the encoder
    private double strayed; // how far it may have moved since its encoder has stopped counting
    private boolean interrupted; // on its way, because its encoder has stopped counting. Once that counts again, it goes on
    private boolean leftThere; // by a driver, while its encoder does not count. Once that does, it is held where it is then

    private boolean away; // its hub does not answer
    private double awaySince;
    private boolean placed; // its encoder has been read since INIT
    private boolean searches; // for the end where it can rest, to find out where it is
    private double resumes; // how many seconds old the place may be that the last program has left it at, or 0
    private int[] restarts = new int[0]; // of the hub of each motor, which was without power each time

    private boolean sentTooEarly; // somewhere, although nobody has set it up yet

    private boolean tuningNow;
    private double testVolts = Double.NaN;
    private int testMotor = -1;

    /** @param motorNames names from the robot configuration; the first one's encoder is used */
    public PositionMotor(String... motorNames) {
        super(motorNames[0]);
        names = motorNames;
        opposed = new boolean[motorNames.length];
        powerFlipped = new boolean[motorNames.length];
        places = new ServoPlaces(motorNames);
    }

    /** A lift, measured in inches from the bottom. */
    public static PositionMotor lift(String... motorNames) {
        return new PositionMotor(motorNames).shownAs("lift");
    }

    /** An arm, measured in degrees: 0 is level with the floor and 90 is straight up. */
    public static PositionMotor arm(String... motorNames) {
        PositionMotor m = new PositionMotor(motorNames).shownAs("arm").tolerance(2);
        m.gravityTurns = true;
        return m;
    }

    /** A turret, measured in degrees: 0 is straight ahead and positive is to the left. */
    public static PositionMotor turret(String... motorNames) {
        return new PositionMotor(motorNames).shownAs("turret").tolerance(1.5);
    }

    /**
     * Use this when servos move it and not motors.
     *
     * <pre>{@code PositionMotor.arm("armLeft", "armRight").servo()}</pre>
     *
     * <p>Then "Lodestar 5: Tune Mechanisms" asks you to move it with the stick to a few places that are easy to see.
     *
     * <p>Continuous servos only know how fast to turn, and not where to. So if these are continuous ones, it also needs an {@link #encoder}:
     *
     * <pre>{@code PositionMotor.turret("turretLeft", "turretRight").servo().encoder("turretEncoder")}</pre>
     */
    public PositionMotor servo() {
        servos = true;
        return this;
    }

    /**
     * The same for servos that aren't continuous, if you know where they go: when a servo is at its position 0, the mechanism is at the first of these
     * places, and at the second one when the servo is at 1. Then nobody has to tune it.
     *
     * <pre>{@code PositionMotor.arm("wrist").servo(-60, 240)}</pre>
     *
     * <p>If two servos face each other, say so with {@code .opposed(1)}.
     */
    public PositionMotor servo(double placeAtZero, double placeAtOne) {
        if (!(Math.abs(placeAtOne - placeAtZero) < Double.MAX_VALUE) || placeAtZero == placeAtOne) {
            throw new IllegalArgumentException("servo(" + placeAtZero + ", " + placeAtOne + ") does not work. Write where the mechanism is when its"
                    + " servo is at 0, and where it is at 1");
        }
        servos = true;
        atZero = placeAtZero;
        atOne = placeAtOne;
        return facesAsWritten();
    }

    /** One that faces the other way is at 0 where the others are at 1. */
    private PositionMotor facesAsWritten() {
        if (Double.isNaN(atZero)) return this;
        for (int i = 0; i < names.length; i++) places.goes(i, reversed != opposed[i] ? atOne : atZero, reversed != opposed[i] ? atZero : atOne);
        return this;
    }

    /** Whether its servos go to a place by themselves. Then nobody has to steer them, and nobody can ask them where they are. */
    private boolean goesByItself() {
        return servos && encoderName == null;
    }

    /**
     * Use this when its encoder does not belong to its motor, such as a REV Through Bore Encoder on the shaft of an arm.
     *
     * <p>Plug it into a motor port that is free, and add it to the robot configuration there as if it were a motor. Or plug it into an analog port if
     * its voltage says how it is turned, as the fourth wire of an Axon servo does. Then Lodestar knows where the mechanism is as soon as the robot is
     * switched on.
     *
     * @param name in the robot configuration
     */
    public PositionMotor encoder(String name) {
        encoderName = name;
        return this;
    }

    /** Encoder ticks for one inch or one degree of movement. The tuner measures this for you. */
    public PositionMotor ticksPerUnit(double value) {
        ticksPerUnit = value;
        return changed();
    }

    public PositionMotor reversed() {
        reversed = true;
        return facesAsWritten();
    }

    /** The motor at this position in the list (0 is the first) faces the other way. */
    public PositionMotor opposed(int index) {
        opposed[index] = true;
        return facesAsWritten();
    }

    /** Where it is when INIT is pressed. The default is 0. */
    public PositionMotor startsAt(double value) {
        start = value;
        return this;
    }

    /** It will never be sent outside these positions. */
    public PositionMotor limits(double lowest, double highest) {
        min = lowest;
        max = highest;
        limitsWritten = true;
        return this;
    }

    /** Top speed and acceleration, in your unit per second and per second squared. Leave it out to go as fast as the motor can. */
    public PositionMotor speed(double fastest, double acceleration) {
        topSpeed = fastest;
        accel = acceleration;
        share = 1;
        speedWritten = true;
        return changed();
    }

    /**
     * Makes it slower than it could be. At 0.5, its top speed and its acceleration are half as high.
     *
     * @param part from 0.05 to 1
     */
    public PositionMotor speed(double part) {
        if (!(part >= 0.05 && part <= 1)) {
            throw new IllegalArgumentException("speed(" + part + ") does not work. Write a part of the top speed from 0.05 to 1, or both the top"
                    + " speed and the acceleration");
        }
        topSpeed *= part / share;
        accel *= part / share;
        share = part;
        return this;
    }

    /** Power that just holds the mechanism still against gravity. For a lift. */
    public PositionMotor gravity(double power) {
        gravity = power;
        gravityTurns = false;
        return changed();
    }

    /** Power that just holds an arm level. The unit must be degrees, with 0 meaning horizontal. */
    public PositionMotor armGravity(double powerWhenLevel) {
        gravity = powerWhenLevel;
        gravityTurns = true;
        return changed();
    }

    /** Draws it on the dashboard as a "lift", an "arm" or a "turret". */
    public PositionMotor shownAs(String newShape) {
        shape = newShape;
        return this;
    }

    /** How close counts as arrived. The default is 0.5. */
    public PositionMotor tolerance(double value) {
        tolerance = value;
        return this;
    }

    /**
     * Power per unit of error, as long as nobody has tuned it. Leave it out, unless it shakes or gives way too easily. When it is more
     * than the motor can follow, it counts as the most that it can.
     */
    public PositionMotor stiffness(double powerPerUnit) {
        stiffness = powerPerUnit;
        return changed();
    }

    /** A number in the code has been set, perhaps even while the robot runs. */
    private PositionMotor changed() {
        if (motors.length > 0 && isSetUp() && !tuned) guess();
        return this;
    }

    /** With the numbers of another kind, it could go anywhere. */
    @Override
    boolean canUse(Map<String, Double> t) {
        if (!t.containsKey("low") || !t.containsKey("topSpeed")) return false;
        if (goesByItself()) return places.areIn(t);
        return t.containsKey("ticksPerUnit") && t.containsKey("full") == servos && t.containsKey("own") == (encoderName != null);
    }

    @Override
    protected void useTuning(Map<String, Double> t) {
        if (goesByItself()) {
            places.read(t);
            readRange(t);
            tuned = true;
            return;
        }
        reversed = t.get("reversed") > 0;
        for (int i = 0; i < names.length; i++) {
            Double flip = t.get("flip" + i);
            opposed[i] = false;
            powerFlipped[i] = flip != null && flip > 0;
        }
        ticksPerUnit = t.get("ticksPerUnit");
        full = t.containsKey("full") ? t.get("full") : FULL;
        zero = t.containsKey("zero") ? t.get("zero") : Double.NaN;
        readRange(t);
        kG = t.get("kG");
        motor.kS = t.get("kS");
        motor.kV = t.get("kV");
        motor.kA = t.get("kA");
        motor.delay = t.get("delay");
        motor.brakesItself = t.containsKey("brakes");
        rate = t.get("rate");
        tilt = t.containsKey("tilt") ? t.get("tilt") : 0; // new in version 0.13, and so is the loss
        motor.loss = t.containsKey("loss") ? t.get("loss") : 0;
        if (!t.containsKey("loss")) { // older tuners often found a delay that was much too short, and with that it would shake
            motor.delay = Math.max(LATE, motor.delay);
            rate = Math.min(rate, rateFor(motor.delay));
        }
        tuned = true;
        motion.knowsWeight();
        motion.knowsSpeed();
    }

    /** Where it begins, where its ends are, and how fast it goes. */
    private void readRange(Map<String, Double> t) {
        start = t.get("start");
        if (limitsWritten) {
            min = Math.max(min, t.get("low"));
            max = Math.min(max, t.get("high"));
        } else {
            min = t.get("low");
            max = t.get("high");
        }
        double fastest = share * t.get("topSpeed"), hardest = share * t.get("acceleration");
        topSpeed = speedWritten ? Math.min(topSpeed, fastest) : fastest;
        accel = speedWritten ? Math.min(accel, hardest) : hardest;
    }

    @Override
    protected Map<String, Double> tune(TuningConsole console) {
        return goesByItself() ? new ServoTuner(this, places, console).run() : new PositionMotorTuner(this, console).run();
    }

    /** Goes a little way to the side where it has more room, and comes back. */
    @Override
    protected String check(TuningConsole console) {
        if (!isSetUp()) throw new TuningConsole.Skipped("nobody has tuned it yet");
        if (max - min > 1e6) throw new TuningConsole.Skipped("it has no limits");
        String title = name().toUpperCase(Locale.US);
        Seen last = LAST.get(name());
        if (last != null) last.turned = 0; // whatever was wrong the last time may be fixed now
        if (goesByItself()) beginsByItself();
        else begins();
        resume(REMEMBERS);
        double from = Math.max(min, Math.min(max, position)), to = from + (max - from >= from - min ? PART : -PART) * (max - min);
        console.announce(title, String.format(Locale.US, "It goes from %.1f to %.1f, and comes back.", from, to), String.format(Locale.US,
                "So it has to be at %.1f now, as before a match. Keep hands and wires away.", from));
        goes(console, title, to);
        goes(console, title, from);
        String did = String.format(Locale.US, "goes from %.1f to %.1f and back", from, to);
        if (!goesByItself() || console.ask(title, "", "Did it go a little way, and come back?", "", "A: yes", "B: no")) return did;
        throw new TuningConsole.Problem(name() + " doesn't go where it should. Check the cable of its servo, and that nothing blocks it."
                + (names.length > 1 ? " Its servos may also push against each other. Then tune it again with \"Lodestar 5: Tune Mechanisms\"." : ""));
    }

    private void goes(TuningConsole console, String title, double to) {
        double began = console.seconds(), since = 0;
        String wrong = null;
        aim(to);
        while (wrong == null && (since < 0.2 || !atGoal())) {
            console.loop(title, "", String.format(Locale.US, "It goes to %.1f.", to), String.format(Locale.US, "Now it is at %.1f.", position));
            since = console.seconds() - began;
            wrong = problem();
            if (wrong == null && (isBlocked() || since > LONGEST)) {
                wrong = String.format(Locale.US, "%s should go to %.1f, but it stays at %.1f. Does something block it%s?", name(), to, position,
                        names.length > 1 ? ", or do its motors push against each other" : "");
            }
        }
        if (wrong == null) return;
        aim(position);
        throw new TuningConsole.Problem(wrong);
    }

    @Override
    protected void connect(Devices from) {
        devices = from;
        if (goesByItself()) {
            places.connect(from);
            beginsByItself();
            return;
        }
        if (!Double.isNaN(atZero)) {
            throw new IllegalStateException(name() + " has an encoder, so its servos are continuous ones. They go to no place by themselves. Write"
                    + " .servo() without the two numbers in Robot.java. Or leave out .encoder(...) if they are normal servos.");
        }
        DeviceSearch search = new DeviceSearch();
        MotorIO[] all = search.find(() -> DeviceSearch.all(names, servos ? each -> new ServoMotor(from.crServo(each)) : from::motor)
                .toArray(new MotorIO[0]));
        EncoderIO own = encoderName == null ? null : search.find(() -> from.encoder(encoderName));
        search.end();
        if (own != null) all[0] = new EncodedMotor(all[0], own);
        motors = all;
        restarts = new int[names.length];
        for (int i = 0; i < names.length; i++) {
            motors[i].setReversed(reversed != opposed[i]);
            motors[i].setBrake(true);
            restarts[i] = motors[i].restarts();
        }
        begins();
    }

    /** Servos stay limp until somebody sends them somewhere. Then they begin where programs begin, or where the last one has left them. */
    private void beginsByItself() {
        time = devices.clock().seconds();
        before = devices.remembers() ? LAST.get(name()) : null;
        seen = null;
        holding = byHand = false;
        motor.delay = LAGS;
        if (!isSetUp()) return;
        min = Math.max(min, places.lowest());
        max = Math.min(max, places.highest());
        if (!tuned && !speedWritten) {
            topSpeed = share * USUALLY * places.range();
            accel = SETS_OFF * topSpeed;
        }
        isAt(start);
    }

    /** From now on, its servos count as being there. */
    private void isAt(double place) {
        position = goal = Math.max(min, Math.min(max, place));
        speed = 0;
        plan.begin(position, 0);
    }

    /** Knows nothing about its cables yet, and takes it that it is where programs begin. */
    private void begins() {
        time = devices.clock().seconds();
        before = devices.remembers() ? LAST.get(name()) : null;
        seen = null;
        encoder = new EncoderWatch(motors);
        powerCheck = new PowerCheck(motors, names);
        silent = turnedNow = blind = wasBlind = interrupted = false;
        jumps = jumps();
        believed = 0;
        motion.trembles = motors.length > 0 && motors[0].turn() > 0 ? TREMBLES : 1.5;
        jumpedLast = false;
        if (turned != 0) ticksPerUnit = turned; // as the code or the tuning says
        turned = 0;
        if (before != null && before.turned != 0 && before.turned == ticksPerUnit) turnAround();
        resumes = 0;
        takePlace();
        holding = byHand = away = false;
        changed();
        pulls = before != null && before.pulls != null && before.tuned == tuned ? before.pulls : usualPulls();
    }

    /** Nobody has seen it move yet, so its weight and its friction are as the tuner has measured them, or somebody has guessed. */
    private GravityFinder usualPulls() {
        double off = tuned ? 0.15 + 0.1 * Math.abs(kG) : kG != 0 ? 0.3 + 0.2 * Math.abs(kG) : 2;
        return new GravityFinder(kG, off, motor.kS, tuned ? 0.35 * motor.kS : 0.6);
    }

    /** Where it begins, by the first reading of its encoder. */
    private void takePlace() {
        placed = motors[0].answers();
        double range = max - min, much = Math.max(3 * tolerance, range < 1e6 ? 0.05 * range : 0);
        if (knowsItsAngle()) {
            standsNear(start);
            if (position < min - much || position > max + much) {
                misplaced = String.format(Locale.US, "%s seems to be at %.1f, but it can only go from %.1f to %.1f. Has somebody taken its encoder off?"
                        + " Then run \"Lodestar 5: Tune Mechanisms\" again.", name(), position, min, max);
            }
            if (resumes > 0) resume(resumes);
            return;
        }
        standsAt(start);
        double place = countedOn(1800);
        if (Math.abs(place - start) > much) {
            misplaced = String.format(Locale.US, "%s seems to be at %.1f, but this program begins with it at %.1f. Put it there, and press"
                    + " INIT again.", name(), place, start);
        }
        if (resumes > 0) resume(resumes);
    }

    /** True if its encoder always knows how it is turned, and the tuner has written down what it says at the place 0. */
    private boolean knowsItsAngle() {
        return !Double.isNaN(zero) && motors[0].turn() > 0 && motors[0].answers();
    }

    /**
     * Where it is by the angle of its encoder. That says the same after each whole turn, so this is the closest place to {@code near} that it can reach.
     *
     * @param none what the encoder says at the place 0
     */
    private double byItsAngle(double near, double none) {
        double turn = motors[0].turn() / Math.abs(unit()), one = (motors[0].ticks() - none) / unit(), reaches = Math.max(min, Math.min(max, near));
        double first = one + turn * Math.rint((reaches - one) / turn), best = first, least = Double.MAX_VALUE;
        for (int i = -1; i <= 1; i++) {
            double place = first + i * turn, odd = Math.abs(place - reaches) + BEYOND_ENDS * Math.max(0, Math.max(min - place, place - max));
            if (odd >= least) continue;
            least = odd;
            best = place;
        }
        return best;
    }

    /**
     * Another place where its encoder says the same, if it may as well be there. Or NaN if that is clearly too far away.
     *
     * @param near where it should be
     * @param from where it was last. It may have stayed there, or stopped on the way
     */
    private double mayAsWellBeAt(double place, double near, double from) {
        double turn = motors[0].turn() / Math.abs(unit());
        for (int way = -1; way <= 1; way += 2) {
            double other = place + way * turn, away = Math.max(Math.min(near, from) - other, other - Math.max(near, from));
            if (away < CLEARLY * turn && other >= min && other <= max) return other;
        }
        return Double.NaN;
    }

    /** At INIT, it is at this place or close to it. */
    private void standsNear(double near) {
        double place = byItsAngle(near, zero), other = mayAsWellBeAt(place, near, near);
        standsAt(place);
        if (Double.isNaN(other)) return;
        misplaced = String.format(Locale.US, "%s seems to be at %.1f, but it may as well be at %.1f, because its encoder says the same there. Put it"
                + " closer to %.1f, and press INIT again.", name(), place, other, near);
    }

    /** From now on it knows that it is here. */
    private void standsAt(double place) {
        misplaced = null;
        searches = false;
        isUnsureBy(0, null);
        zeroTicks = motors[0].ticks() - place * unit();
        position = goal = stoodAt = surelyAt = jumpedTo = place;
        speedAhead = extra = usualLoad = 0;
        plan.begin(place, 0);
        motion.reset(time, place);
        triesAgain();
    }

    /** What blocked its last way may be no problem for the next one. */
    private void triesAgain() {
        shaking.begin();
        if (held) motion.unknown = usualLoad;
        motion.triesAgain();
        held = slips = false;
        answeredAt = Double.NaN;
        heldAt = position;
        heldSince = heldLast = triesSince = time;
        triedLast = -1e9;
    }

    @Override
    protected void resume(double seconds) {
        if (goesByItself()) {
            if (before != null && isSetUp() && Clock.SYSTEM.seconds() - before.at <= seconds) isAt(before.position);
            return;
        }
        resumes = seconds;
        if (knowsItsAngle()) {
            if (before != null && Clock.SYSTEM.seconds() - before.at <= seconds) standsNear(before.position);
            return;
        }
        double place = countedOn(seconds);
        if (Double.isNaN(place)) return;
        standsAt(place);
        isUnsureBy(before.doubt, "its hub had no power");
    }

    /** Where the last program would say that it is now, or NaN if that is older than this or cannot be true. */
    private double countedOn(double seconds) {
        if (before == null || !isSetUp() || Clock.SYSTEM.seconds() - before.at > seconds) return Double.NaN;
        double ticks = rawTicks();
        if (ticks == 0 && Math.abs(before.ticks) > 20) return Double.NaN; // the hub was without power and has begun from zero
        double place = before.position + (ticks - before.ticks) * direction() / unit(), room = 0.1 * (max - min);
        return place < min - room || place > max + room ? Double.NaN : place;
    }

    /** For tests: after a restart of the app nobody knows anything. */
    static void forgetAll() {
        LAST.clear();
    }

    /** For the next program. Before this one has moved it, the last one still knows better where it is. */
    private void remember() {
        if (seen == null) {
            if (!holding) return;
            seen = new Seen();
            if (devices.remembers()) LAST.put(name(), seen);
        }
        seen.position = position;
        seen.at = Clock.SYSTEM.seconds();
        if (goesByItself()) return;
        seen.ticks = rawTicks();
        seen.heavy = motor.kA / motor.kV;
        seen.pulls = pulls;
        seen.tuned = tuned;
        seen.doubt = doubt;
        seen.turned = turned;
        seen.fastest = motion.learnsSpeed() ? 0 : 12 / motor.kV * Math.abs(unit());
    }

    /** What the hub has counted, no matter which way the mechanism calls up. */
    private double rawTicks() {
        return direction() * motors[0].hubTicks();
    }

    private int direction() {
        return reversed != opposed[0] ? -1 : 1;
    }

    @Override
    public String problem() {
        if (encoder != null && encoder.hasNoPower()) return name() + "'s motor gets no power. Check its cable.";
        if (silent) {
            return name() + "'s encoder does not count. Check its cable" + (servos ? ", and the one of its servo. " : ". ")
                    + (servos || motors[0].turn() > 0 ? "Until it does, " : "Until the next INIT ") + "only the stick moves it.";
        }
        if (encoder != null && encoder.hasNeverCounted() && isBlocked()) {
            return name() + " has not moved yet, although its " + (servos ? "servo" : "motor") + " pushes. Something holds it, or a cable is off: "
                    + "the one of its encoder, or of its " + (servos ? "servo." : "motor.");
        }
        if (blind) return name() + "'s encoder does not count. Check its cable. Until then Lodestar only knows where it is from the motor's power.";
        if (lost != null) return lost;
        if (wasBlind) return name() + "'s encoder did not count for a moment. Check its cable.";
        if (encoder != null && encoder.hadNoPower()) return name() + "'s motor got no power for a moment. Check its cable.";
        if (turned != 0) {
            return String.format(Locale.US, "%s's encoder counts down when its motor pushes up, so Lodestar has turned it around. %s", name(),
                    tuned ? "Its cables are not where they were. Run \"Lodestar 5: Tune Mechanisms\" again."
                    : "Write ticksPerUnit(" + -turned + ") in Robot.java.");
        }
        if (sentTooEarly) {
            return name() + " can't go to a place yet, because nobody has tuned it. Run \"Lodestar 5: Tune Mechanisms\" once. Until then "
                    + (goesByItself() ? "it stays limp." : "only the stick moves it.");
        }
        String weak = powerCheck == null ? null : powerCheck.problem(name());
        return weak != null ? weak : misplaced != null ? misplaced : super.problem();
    }

    /** The encoder counts the other way than everyone thought. */
    private void turnAround() {
        turned = turned == 0 ? ticksPerUnit : 0;
        zeroTicks += 2 * stoodAt * unit();
        ticksPerUnit = -ticksPerUnit;
    }

    /** Whether it can move that way, as far as anybody knows. Without limits, a lift or an arm mostly begins at its lowest place. */
    private boolean hasRoom(double way) {
        if (max - min > 1e6) return way > 0 || "turret".equals(shape());
        return way > 0 ? max - position > 0.1 * (max - min) : position - min > 0.1 * (max - min);
    }

    /** Looks whether the encoder says what the motor does. */
    private void watchEncoder(double seconds) {
        encoder.trembles(motor.kV * trembles());
        encoder.see(motor.kV * speed, power * battery, kG * gravityShape(), hasRoom(power), seconds);
        if (encoder.isBackward() && !turnedNow) {
            turnedNow = true;
            turnAround();
            encoder = new EncoderWatch(motors);
            position = (motors[0].ticks() - zeroTicks) / unit();
            speed = -speed;
            pulls = usualPulls();
            motion.goesOn(motors[0].readAt(), position, speed, oneTick());
            begins = true;
            extra = usualLoad = 0;
            triesAgain();
        } else if (encoder.isSilent() && tuned && !servos) {
            goBlind();
        } else if (encoder.isSilent() || encoder.isBackward()) {
            loseSight();
        }
    }

    /** Asks for the current of the motor if the encoder does not count as it should, see {@link EncoderWatch}. */
    private boolean movesUnseen() {
        double since = time - motor.delay, own = motor.kV * (blind ? speed : motion.unseenSpeed);
        // An encoder that counts finer than the one on the motor misses more of its ticks before that means anything.
        double missing = blind ? Double.NaN : motion.missing() * Math.min(1 / oneTick(), motor.kV / 12 * USUAL);
        double top = motors[0].topTicksPerSecond(), fastest = 12 / motor.kV / oneTick();
        if (top < fastest) fastest = top;
        return encoder.movesUnseen(motion.leastBetween(since - 0.012, since + 0.012), battery, own, missing, fastest, time);
    }

    /**
     * Its encoder always says how it is turned, and now that is something else. Nothing can have brought it there in so short a time. If it has counted
     * until now, its cable has come off. Otherwise it may make contact again, and nobody can tell before it has been pushed. Or it did not count for a
     * while, and now it does.
     */
    private void isSomewhereElse() {
        boolean jumped = jumps != motors[0].jumps(), comesOff = jumped && hasCounted(), goesOn = holding ? !byHand : silent && interrupted;
        jumps = motors[0].jumps();
        if (!isSetUp() || tuningNow || homing || blind) return;
        double last = goal, now = motors[0].readAt();
        motion.goOnUnseen(now);
        boolean stood = !jumped && !jumpedLast && motors[0].turn() > 0; // without its cable it would have said something else, so nothing has moved it
        double near = stood ? surelyAt : jumped ? probablyAt() : probablyAt() + further, unseen = motion.unseen;
        if (comesOff) {
            motion.follow(now); // its last readings were odd, and it went on meanwhile
            near = motion.position();
        }
        double rolls = motion.speed();
        if (motors[0].turn() > 0) {
            double unsure = doubt, place = byItsAngle(near, zeroTicks), from = jumped && jumpedLast ? (surelyAt + near) / 2 : surelyAt; // it had no power
            double other = comesOff ? Double.NaN : mayAsWellBeAt(place, near, from);
            standsAt(place);
            isUnsureBy(Double.isNaN(other) ? unsure : Math.abs(other - place), "its encoder did not count");
            if (comesOff) motion.goesOn(now, position, rolls, oneTick()); // it takes a while until it stops
        } else { // it has counted on from there, but perhaps not all of it
            standsAt((motors[0].ticks() - zeroTicks) / unit());
            isUnsureBy(strayed, "its encoder did not count");
        }
        surelyAt = near;
        further = comesOff ? unseen - near : 0;
        jumpedLast = jumped;
        wasBlind = true;
        silent = comesOff || ++believed > JUMPS;
        encoder.trembles(motor.kV * trembles());
        encoder.hasJumped();
        if (!leftThere && goesOn) aim(last);
        if (leftThere && !silent) aim(position);
    }

    /** Whether its encoder has counted since its last jump. */
    private boolean hasCounted() {
        return Math.abs(position - jumpedTo) > TREMBLES * oneTick();
    }

    /** Since its encoder has jumped or stopped counting, it has only gone on by its power. */
    private double probablyAt() {
        return surelyAt + motion.unseen - jumpedTo;
    }

    /** Whether an encoder that did not count for a while does so again, and can still tell about where it is. */
    private boolean countsAgain() {
        return silent && (servos || motors[0].turn() > 0) && believed <= JUMPS
                && Math.abs((motors[0].ticks() - zeroTicks) / unit() - jumpedTo) > TREMBLES * oneTick();
    }

    /** Its encoder has missed this way, because its cable was off, and goes on from there. */
    private void hasOverlooked(double way) {
        if (way == 0) return;
        zeroTicks -= way * unit();
        position += way;
        heldAt += way;
        surelyAt += way;
        jumpedTo += way;
        isUnsureBy(doubt + 0.1 * Math.abs(way), "its encoder did not count");
        wasBlind = begins = true;
    }

    /** The volts of a short push now and then, see {@link #TRIES}. */
    private double tries() {
        double seconds = time - triesSince;
        boolean helps = interrupted && believed <= JUMPS && (servos && !jumpedLast || mayBeBack());
        if (!helps || seconds % 1 < 1 - SHORT - motor.delay - encoder.slow()) return 0;
        return seconds % 2 < 1 ? ASKS + motor.kS : -ASKS - motor.kS;
    }

    /** Whether its encoder says about what it has to say where the mechanism is by now. Then its cable may be back, and nothing has jumped. */
    private boolean mayBeBack() {
        double turn = motors[0].turn() / Math.abs(unit()), there = probablyAt(), orThere = there + further;
        return turn > 0 && (Math.abs(byItsAngle(there, zeroTicks) - there) < ABOUT * turn + 0.1 * Math.abs(there - surelyAt)
                || Math.abs(byItsAngle(orThere, zeroTicks) - orThere) < ABOUT * turn + 0.1 * Math.abs(orThere - surelyAt));
    }

    /** From now on nobody knows where it is, nor does the next program. */
    private void loseSight() {
        silent = true;
        strayed = 0;
        triesSince = time;
        if (hasCounted()) {
            surelyAt = jumpedTo = position;
            further = 0;
            jumpedLast = !servos; // perhaps they have no power. How much a motor draws says that
        }
        if (devices.remembers()) LAST.remove(name());
    }

    private void goBlind() {
        if (motion.isAnyonesGuess() || motors[0].turn() > 0) { // it could go anywhere, and nobody would notice. Or it soon knows its angle again
            loseSight();
            return;
        }
        blind = wasBlind = true;
        blindTicks = motors[0].ticks();
        motion.believeUnseen();
        beginsAgain();
    }

    /** What it believed until now was wrong. */
    private void beginsAgain() {
        position = motion.position();
        speed = motion.speed();
        begins = true;
        extra = 0;
        triesAgain();
    }

    /** Nobody can tell what it does now. As soon as anything gets to its hub again, it should stop. */
    private void isAway() {
        time = devices.clock().seconds();
        if (!away) {
            awaySince = time;
            lastVolts = power * battery;
        }
        away = true;
        send(0, battery);
    }

    /** Its hub answers again. */
    private void comesBack() {
        boolean hasPower = !hasRestarted() && !(away && devices.clock().seconds() - awaySince > 2);
        if (!placed) {
            double last = goal;
            takePlace();
            if (holding) aim(last);
        } else if (hasRestarted()) {
            hasMovedOn();
        }
        away = false;
        for (int i = 0; i < motors.length; i++) restarts[i] = motors[i].restarts();
        time = devices.clock().seconds();
        encoder.goesOn();
        if (blind) return;
        position = (motors[0].ticks() - zeroTicks) / unit();
        speed = motors[0].ticksPerSecond() / unit();
        motion.goesOn(motors[0].readAt(), position, speed, oneTick());
        if (!hasPower) motion.isLetGo();
        begins = true;
        extra = usualLoad = 0;
        triesAgain();
        if (holding && !byHand) aim(goal);
    }

    /** Its hub was without power for a moment. */
    private boolean hasRestarted() {
        return restarts[0] != motors[0].restarts();
    }

    /** Its hub was without power, so its motor has let go of it, and nobody has counted how far it went then. */
    private void hasMovedOn() {
        double now = motors[0].readAt(), helpers = 0;
        for (int i = 1; i < motors.length; i++) if (restarts[i] == motors[i].restarts()) helpers++; // they sit on another hub
        motion.follow(Math.min(now, motors[0].lostAt()));
        UnseenWay way = new UnseenWay(motor, this::gravityShape, pulls, min, max);
        way.massIsOffBy(motion.weightIsOffBy());
        way.hasHelpers(helpers / motors.length, away ? lastVolts : power * battery, (away ? awaySince + motor.delay : now) - motion.time());
        way.take(now - motion.time(), motors[0].ticksPerSecond() / unit(), oneTick());
        zeroTicks = motors[0].ticks() - way.place * unit();
        isUnsureBy(doubt + way.doubt, "its hub had no power");
    }

    /** Its place may be so far off. @param why such as "its hub had no power" */
    private void isUnsureBy(double most, String why) {
        doubt = most;
        lost = null;
        if (doubt < Math.max(2 * tolerance, 0.02 * Math.min(1000, max - min))) return;
        lost = name() + "'s place may be off by up to " + round(doubt) + ", because " + why + " for a moment. "
                + (restsAt(min) || restsAt(max) ? "Send it to " + round(restsAt(min) ? min : max) + " once, and Lodestar knows it again."
                : "Put it where it belongs at INIT, and press INIT again.");
    }

    private static String round(double value) {
        return String.format(Locale.US, Math.abs(value) < 10 ? "%.1f" : "%.0f", value).replace(".0", "");
    }

    /** How far off its place may be while its encoder counts, because it did not for a while. Or 0 if that is next to nothing. */
    private double unsure() {
        return blind || doubt < 0.5 * tolerance ? 0 : doubt;
    }

    /** True if it has rested at this end at INIT, without any power. So something stops it there, and it can find out exactly where it is. */
    private boolean restsAt(double end) {
        double pull = kG * gravityShape(end);
        return Math.abs(end - start) <= tolerance && (end == min ? pull > motor.kS || "lift".equals(shape()) : pull < -motor.kS);
    }

    /** How far it may go past one of its ends, because that may be further away than it seems. */
    private double past(double end) {
        double unsure = unsure();
        return unsure == 0 ? 0 : restsAt(end) ? 3 * unsure + tolerance : byHand ? unsure : 0;
    }

    /** How fast it may go while it is not sure where its ends are. It slows down before it could run into one of them. */
    private double careful() {
        double way = byHand ? manual : plan.speed != 0 ? plan.speed : goal - plan.position, slow = 0.15 * topSpeed;
        double room = (way > 0 ? max - plan.position : plan.position - min) - 1.5 * unsure();
        return Math.sqrt(slow * slow + 2 * accel * Math.max(0, room));
    }

    /** Something stops it, and one of its ends should be close. Then that is the end, and from now on it knows again where it is. */
    private boolean findsItsEnd() {
        double end = plan.position > position ? max : min, last = goal;
        if (unsure() == 0 || Math.abs(end - position) > 2 * unsure() + tolerance || !pushesHard()) return false;
        if (servos && doubt > 0.1 * (max - min) && !restsAt(end)) return false; // it may as well be anything else
        boolean hand = byHand;
        standsAt(end);
        aim(last);
        byHand = hand;
        return true;
    }

    /** Its motor surely gets more volts than its weight and its friction could take. */
    private boolean pushesHard() {
        double way = Math.signum(plan.position - position), shape = gravityShape();
        double off = Math.sqrt(shape * shape * pulls.unsureGravity + 2 * way * shape * pulls.both + pulls.unsureFriction);
        return way * (power * battery - pulls.gravity * shape) > pulls.friction + 2 * off + MOVES;
    }

    /** Its encoder does not count, so it goes by the model alone. That gets less exact with every inch, and faster so for a heavy arm. */
    private void goOnBlind() {
        double before = position;
        motion.follow(motors[0].readAt());
        position = motion.position();
        speed = motion.speed();
        double moved = Math.abs(position - before), steep = Math.abs(kG * (gravityShape(position + 1) - gravityShape(position)));
        doubt += moved * ((tuned ? 0.03 : 0.2) + (speed == 0 ? 0 : steep / motor.kV * doubt / Math.abs(speed)));
        if (Math.abs(motors[0].ticks() - blindTicks) > 1.5) { // it counts again
            zeroTicks = motors[0].ticks() - position * unit();
            blind = false;
            motion.isHeld(); // that it moves in another way than the model said has nothing to do with its weight
        } else if (!movesUnseen()) { // it is the motor that does nothing, and the encoder was right
            motion.reset(motors[0].readAt(), (blindTicks - zeroTicks) / unit());
            beginsAgain();
            blind = wasBlind = false;
        } else if (doubt > Math.min(0.1 * (max - min), 20 * tolerance) && plan.isAtRest()) {
            silent = true;
        }
    }

    /**
     * Nobody has tuned it, so all it knows is written in the code. The rest is guessed from the type of its motor. How heavy it is, it finds
     * out while it moves.
     */
    private void guess() {
        Seen last = seen != null ? seen : before;
        boolean knows = last != null && last.fastest > 0;
        double top = motors[0].topTicksPerSecond(); // or NaN
        double free = knows ? last.fastest / Math.abs(ticksPerUnit)
                : encoderName != null ? "lift".equals(shape()) ? LIFTS : TURNS : 1.15 * top / Math.abs(ticksPerUnit);
        // Whether it surely has another encoder than the motor's own.
        boolean another = !knows && (encoderName != null || speedWritten && topSpeed / share > free);
        if (speedWritten) {
            if (!knows) free = Math.max(free, 1.3 * topSpeed / share);
        } else {
            topSpeed = 0.6 * share * free;
            accel = 3 * topSpeed;
        }
        motor.kV = 12 / free;
        motor.kA = (last == null ? 0.15 : Math.max(0.05, Math.min(0.45, last.heavy))) * motor.kV;
        motor.kS = 0.5;
        motor.loss = 0.1;
        motor.delay = LATE;
        motion.findWeight();
        kG = 12 * gravity;
        if (knows) motion.knowsSpeed();
        else motion.findSpeed(kG != 0 || "turret".equals(shape()), another);
        if (rate <= 0) rate = 8;
    }

    /**
     * Nobody has seen yet how fast its motor can move it, because its encoder may be another one than the motor's own. So its first move
     * begins with a steady push, and nothing corrects that until it has shown enough.
     */
    private void feel(double battery) {
        double end = !byHand ? goal : Math.abs(manual) < STICK_RESTS ? position : manual > 0 ? max : min;
        double left = Math.abs(end - position), hold = kG * gravityShape();
        plan.limits(min, max, topSpeed, accel);
        plan.beginAgain(motion.soon, motion.soonSpeed);
        begins = feels = true;
        heldAt = position;
        heldSince = heldLast = triesSince = time;
        double push = left <= tolerance ? 0 : motion.firstPush(time, Math.signum(end - position), 0.3 * left, WEIGHS * gravityShape(), oneTick());
        send(!Double.isNaN(push) ? hold + push : Math.abs(hold) < 1 ? 0 : hold, battery); // without any power, the motor brakes best
    }

    /** It shakes, so what it believes about its motor must be wrong. Its next push has to show that once more. */
    private void beginsFromScratch() {
        seen = before = null;
        guess();
        motion.goesOn(motion.time(), position, motors[0].ticksPerSecond() / unit(), oneTick());
        extra = usualLoad = 0;
        triesAgain();
    }

    /** Now it has shown how fast its motor can move it. */
    private void knowsItsSpeed() {
        if (speedWritten) return;
        topSpeed = 0.6 * share * 12 / motor.kV;
        accel = 3 * topSpeed;
    }

    /** How firmly it can correct without shaking when its motor reacts this late. */
    static double rateFor(double delay) {
        return Math.min(18, 0.45 / (0.02 + delay));
    }

    /** For a stiffness that is written in power per unit. That has to stay the same, whatever turns out about the weight. */
    private double rateOf(double powerPerUnit) {
        double half = 0.3 * motor.kV / motor.kA;
        return Math.sqrt(half * half + 12 * powerPerUnit / motor.kA) - half;
    }

    /** Volts for each unit that it is away from its plan. */
    private double spring() {
        return motor.kA * rate * rate + 0.6 * ownDamping() * rate;
    }

    /** Volts that the motor makes by itself for one unit per second. No mechanism is so light that it settles sooner than this. */
    private double ownDamping() {
        return Math.min(motor.kV, motor.kA / 0.035);
    }

    /** False until it has been tuned or given {@link #ticksPerUnit}, or {@link #servo(double, double)}. Until then it will not move. */
    public boolean isSetUp() {
        return goesByItself() ? places.areKnown() : ticksPerUnit != 0;
    }

    private double unit() {
        return ticksPerUnit == 0 ? 1 : ticksPerUnit;
    }

    /** Moves to a position and finishes when it gets there. It keeps holding afterward. */
    public Command to(double value) {
        return to(() -> value, false).named(name() + " to " + value).doing(value);
    }

    /**
     * Keeps following a changing position, such as a turret aiming at a goal, until stopped.
     *
     * <p>A turret points the same way after a whole turn. So when it is at its end, it waits there until it can go on from the other side.
     */
    public Command follow(DoubleSupplier value) {
        Newest<DoubleSupplier> newest = new Newest<>(value);
        return to(() -> newest.get().getAsDouble(), true).named(name() + " follow").doing(newest);
    }

    private Command to(DoubleSupplier value, boolean forever) {
        return new Command() {
            private final MotionFit moving = new MotionFit(0.05);

            @Override
            protected void start() {
                double now = known(value.getAsDouble());
                if (forever) now = closest(now);
                scheduler().takeTurn();
                double seconds = devices.clock().seconds();
                moving.begin(now, seconds);
                sentTooEarly = !isSetUp();
                aim(now);
                if (seconds - sentAt > 0.1 && !isStillHeld()) triesAgain(); // or the program sends it a little further in every loop
                sentAt = seconds;
            }

            @Override
            protected void run() {
                if (!forever) return;
                double now = closest(known(value.getAsDouble()));
                scheduler().takeTurn();
                moving.isAt(now, devices.clock().seconds(), 3 * tolerance);
                aim(now, moving.speed);
            }

            @Override
            protected boolean isDone() {
                return !forever && (atGoal() || isBlocked());
            }

            /** Unless somebody has sent it to another place meanwhile. A driver who moves it by hand has it. */
            @Override
            protected boolean isStillDone() {
                return byHand || goal == inside(value.getAsDouble());
            }

            @Override
            protected String failure() {
                return isBlocked() || silent || away ? "gave up" : null;
            }
        }.needs(this);
    }

    /** Drives it by hand from -1 to 1, such as from a joystick. It holds where you let go. */
    public Command manual(DoubleSupplier power) {
        Newest<DoubleSupplier> newest = new Newest<>(power);
        return new Command() {
            @Override
            protected void run() {
                double now = newest.get().getAsDouble();
                scheduler().takeTurn();
                byHand = true;
                leftThere = false;
                manual = isNumber(now, "power") ? now : 0;
            }

            @Override
            protected void end(boolean interrupted) {
                scheduler().takeTurn();
                aim(isSetUp() ? plan.restingPlace() : position);
                leftThere = silent;
            }
        }.needs(this).named(name() + " manual").doing(newest);
    }

    /**
     * Pushes gently against a hard stop until it stops moving, then calls that place {@code value}.
     * Use it to zero a lift that may not have started at the bottom.
     */
    public Command homeAgainstStop(double power, double value) {
        return home(null, power, value);
    }

    /**
     * Moves gently until a switch or another sensor sees it, then calls that place {@code value}. If that sees nothing, it goes on to the stop.
     *
     * <pre>{@code robot.lift.homeAt(robot.bottom, -0.3, 0)}</pre>
     */
    public Command homeAt(Sensor sensor, double power, double value) {
        return home(sensor, power, value);
    }

    private Command home(Sensor sensor, double power, double value) {
        return new Command() {
            private double still;

            @Override
            protected void start() {
                still = 0;
                homing = !goesByItself(); // these know where they are
            }

            @Override
            protected void run() {
                scheduler().takeTurn();
                if (!homing) return;
                byHand = true;
                manual = isNumber(power, "power") ? power : 0;
                if (elapsed() < 0.25 || Math.abs(speed) > topSpeed * 0.02) still = elapsed();
            }

            @Override
            protected boolean isDone() {
                return !homing || elapsed() - still > 0.2 || sensor != null && sensor.sees();
            }

            @Override
            protected void end(boolean interrupted) {
                if (!homing) return;
                scheduler().takeTurn();
                homing = false;
                if (!interrupted && !silent && isNumber(value, "place at the stop")) standsAt(value);
                aim(position);
            }
        }.needs(this).named(name() + " home").doing(sensor, power, value);
    }

    /** Sets where to go, without a command. */
    public void aim(double value) {
        lock.lock();
        try {
            sentTooEarly = !isSetUp();
            aim(value, 0);
        } finally {
            lock.unlock();
        }
    }

    /** Call this only from the robot's loop, or from commands that have taken their turn. Anything else has to hold the lock. */
    private void aim(double value, double itsSpeed) {
        takeOver();
        leftThere = false;
        double last = goal;
        goal = inside(value);
        if (Math.abs(goal - last) > tolerance && !((goal - position) * (last - position) > 0 && isStillHeld())) triesAgain();
        double moves = goal == value ? Math.max(-topSpeed, Math.min(topSpeed, itsSpeed)) : 0;
        follows = moves != 0;
        // The plan is for the moment when this loop's power reaches the motor. Until then it still goes on from the last loop.
        double early = moves == 0 ? 0 : devices.clock().seconds() - time - motor.delay;
        plan.goTo(goal - moves * early, moves);
        byHand = false;
        // It goes on beyond the end where it can rest, until something stops it.
        double end = goal - min <= tolerance ? min : max;
        searches = moves == 0 && unsure() > 0 && Math.abs(goal - end) <= tolerance && restsAt(end);
        if (searches) plan.goTo(end + (end == min ? -1 : 1) * past(end), 0);
    }

    private double inside(double value) {
        return Math.max(min, Math.min(max, known(value)));
    }

    /** A turret points this way at several places. This is the closest one to where it is going now, or the closest that it can reach. */
    private double closest(double value) {
        if (!"turret".equals(shape)) return value;
        double around = value + 360 * Math.round((goal - value) / 360), best = around, least = Double.MAX_VALUE;
        for (int i = -1; i <= 1; i++) {
            double its = around + 360 * i, away = Math.abs(its - goal);
            if (its < min || its > max || away >= least) continue;
            least = away;
            best = its;
        }
        return best;
    }

    /** After a division by zero, the team's code may ask for something that is no place. Then it keeps its last goal. */
    private double known(double value) {
        if (value == Double.POSITIVE_INFINITY && max < Double.MAX_VALUE) return max; // as high as it can go is a place, too
        if (value == Double.NEGATIVE_INFINITY && min > -Double.MAX_VALUE) return min;
        return isNumber(value, "goal") ? value : goal;
    }

    /** From now on it follows the plan. That begins with what the mechanism does at the moment. */
    private void takeOver() {
        if (holding) return;
        if (!goesByItself()) plan.begin(motion.soon, motion.soonSpeed); // otherwise it begins where the servos count as being
        holding = begins = true;
    }

    public double position() {
        return position;
    }

    /** Where it is going, or where it would come to rest if the driver let go of the stick now. */
    public double goal() {
        return goal;
    }

    public double lowest() {
        return min;
    }

    public double highest() {
        return max;
    }

    /** Units per second. */
    public double speed() {
        return speed;
    }

    /**
     * True when it is there. While it only flies past on its way to somewhere else, it is not. When it cannot know where it is, this is true
     * as well, so that an autonomous goes on without it.
     */
    public boolean atGoal() {
        if (goesByItself()) return !isSetUp() || holding && Math.abs(goal - position) <= tolerance && plan.arrives();
        if (away) return time - awaySince > GIVES_UP;
        if (holding && !silent && motion.feels()) return Math.abs(goal - position) <= tolerance && Math.abs(speed) < 5 * tolerance;
        return !isSetUp() || silent || holding && !searches && Math.abs(goal - position) <= tolerance && plan.arrives() && stays();
    }

    /**
     * True when something has kept it from moving on for so long that a {@link #to} no longer waits for it. It goes on pushing, though not
     * with all of its power, and moves on once the way is free.
     */
    public boolean isBlocked() {
        return held && time - triesSince > givesUp();
    }

    /** Servos that something holds don't get all of their power again right away, however often somebody sends them on. */
    private boolean isStillHeld() {
        return servos && held && time - triesSince < SERVOS_TRY_AGAIN;
    }

    /** Before the tuner has measured its servos, friction may hold them as well as anything else. Then they get as much time as a motor. */
    private double givesUp() {
        return servos && tuned ? SERVOS_GIVE_UP : GIVES_UP;
    }

    /**
     * Whether servos that something seems to block have to be pushed back now, because their encoder has not counted since then, see {@link #ASKS}. Once
     * it has shown there that it counts, nobody asks again until they are sent somewhere else.
     */
    private boolean asks() {
        if (asksFor != heldSince) {
            asksFor = heldSince;
            asksSince = time;
            asksAt = position;
            asks = servos && !(Math.abs(position - answeredAt) < springs());
        }
        if (asks && Math.abs(position - asksAt) > (motors[0].turn() > 0 ? TREMBLES : 2.5) * oneTick()) {
            asks = false;
            if (!tuned) triesAgain(); // nobody knows how much power brings it back there, so it needs another try
            answeredAt = asksAt;
        }
        if (asks && time - asksSince > motor.delay + ANSWERS + encoder.slow()) loseSight();
        return asks;
    }

    /** Whether it follows its plan so well that it won't leave its goal again. */
    private boolean stays() {
        double off = plan.position - motion.soon, faster = plan.speed - motion.soonSpeed;
        return Math.abs(off) + 0.4 * Math.abs(faster) / rate <= tolerance;
    }

    private double gravityShape() {
        return gravityShape(silent ? probablyAt() : position);
    }

    /** Its servos are always told to go where the plan is, and they get there a little later. */
    private void guide() {
        double now = devices.clock().seconds(), dt = Math.min(now - time, 0.1);
        time = now;
        if (!isSetUp() || tuningNow && !Double.isNaN(testVolts)) {
            holding = false;
            return;
        }
        remember();
        if (byHand) {
            takeOver();
            plan.go(Math.abs(manual) < STICK_RESTS ? 0 : manual * topSpeed);
            goal = plan.restingPlace();
        }
        if (!holding) return; // nobody has sent it anywhere yet, so it stays limp
        plan.limits(min, max, topSpeed, accel);
        plan.advance(dt);
        double last = position;
        position += (1 - Math.exp(-dt / LAGS)) * (plan.position - position);
        if (Math.abs(plan.position - position) < 0.02 * tolerance) position = plan.position;
        speed = dt > 0 ? (position - last) / dt : 0;
        if (toldAt >= 0 && time - toldAt < FRAME) return;
        toldAt = time;
        places.bringTo(plan.position);
    }

    @Override
    protected void update(double dt) {
        if (goesByItself()) {
            guide();
            return;
        }
        if (motors.length == 0) return;
        motors[0].ticks();
        if (!motors[0].answers()) {
            isAway();
            return;
        }
        if (away || hasRestarted()) comesBack();
        if (jumps != motors[0].jumps() || countsAgain()) isSomewhereElse();
        if (blind) {
            goOnBlind();
        } else {
            position = (motors[0].ticks() - zeroTicks) / unit();
            speed = motors[0].ticksPerSecond() / unit();
        }
        double now = devices.clock().seconds();
        dt = now - time;
        time = now;
        loopTime += 0.05 * (Math.min(dt, 0.1) - loopTime);
        if (isSetUp() && !tuningNow && !silent && !homing && !blind) watchEncoder(dt);
        if (isSetUp() && !tuningNow && !silent) {
            double given = power * battery, own = motor.kV * speed;
            powerCheck.see(own * given < 0 || Math.abs(own) > Math.abs(given) ? 0 : given - own, motor.delay, time); // then it brakes or coasts
        }
        if (!silent) remember();
        boolean rests = !byHand && isBlocked() && !slips; // it no longer pushes with all of its power
        if (isSetUp()) {
            // Close to its goal friction can hold it. That is learned more carefully, see learnExtra.
            motion.most = LOADS + (tuned || kG != 0 || "turret".equals(shape()) ? Math.abs(kG) : HEAVY);
            boolean learns = holding && !(plan.isAtRest() && Math.abs(plan.position - position) < tolerance);
            motion.usual = usualLoad;
            double jumpedBy = silent ? jumpedTo - surelyAt : 0; // then its encoder says that it is somewhere else
            motion.lowest = min + jumpedBy;
            motion.highest = max + jumpedBy;
            if (!blind && motors[0].readOnTime()) {
                double last = motion.time(), volts = Math.abs(motor.kV * motion.speed());
                if (servos && tuned && motors[0].turn() == 0) {
                    motion.matters = 5 * tolerance;
                    motion.mattersOnTheWay = tolerance;
                }
                motion.read(motors[0].readAt(), position, oneTick(), learns);
                hasOverlooked(motion.overlooked());
                if (!tuned && !speedWritten && !motion.feels()) knowsItsSpeed();
                if (learns && !held && !homing && !tuningNow && volts > MOVES) {
                    double way = Math.signum(motion.speed());
                    pulls.learn(kG * gravityShape() + motor.kS * way - motion.unknown, gravityShape(), way, motion.pushed(), motion.time() - last);
                }
                if (!silent && !homing && !tuningNow && movesUnseen()) goBlind();
            }
            motion.lookAhead(time + motor.delay); // to the moment when this loop's power reaches the motor
        }
        double battery = voltage();
        if (tuningNow && !Double.isNaN(testVolts)) {
            send(testVolts == 0 || listens() ? testVolts : power * battery, battery);
            return;
        }
        if (!isSetUp() || silent) { // it doesn't know where it is, so it only does what the stick says
            if (holding || byHand) interrupted = !byHand && !leftThere;
            holding = false;
            boolean lately = time - triesSince < TRIES;
            if (silent) strayed = Math.max(strayed, Math.abs(probablyAt() - surelyAt));
            double holds = silent ? kG * (!gravityTurns ? 1 : lately ? gravityShape(probablyAt()) : 0) : byHand && !gravityTurns ? 12 * gravity : 0;
            send(holds + (byHand ? manual * battery : silent && lately ? tries() : 0), battery);
            return;
        }
        if (byHand && blind) { // where its ends are is no longer certain enough to stop there
            plan.begin(motion.soon, motion.soonSpeed);
            goal = position;
            holding = true;
            begins = false;
            speedAhead = extra = 0;
            send(Math.abs(manual) < STICK_RESTS ? kG * gravityShape() - usualLoad : manual * battery + kG * gravityShape() - usualLoad, battery);
            return;
        }
        if (byHand && homing) {
            holding = false;
            motion.unknown = 0;
        }
        double load = rests ? usualLoad : motion.unknown, hold = kG * gravityShape() - load;
        if (byHand && homing) {
            drive(manual * battery + hold, battery, motion.soonSpeed);
            return;
        }
        if (byHand) takeOver();
        if (!holding) {
            send(0, battery);
            return;
        }
        if (motion.feels() && !blind) {
            feel(battery);
            return;
        }
        if (begins) { // now that its encoder has been read
            plan.beginAgain(motion.soon, motion.soonSpeed);
            speedAhead = plan.speed;
            begins = false;
        }
        double left = goal - plan.position;
        if (feels) brakes = byHand ? 0 : plan.speed * left > 0 ? 1.1 * plan.speed * plan.speed / (2 * Math.abs(left)) : Double.MAX_VALUE;
        else if (plan.speed == 0 || byHand) brakes = 0;
        feels = false;
        if (byHand) {
            boolean letGo = Math.abs(manual) < STICK_RESTS;
            if (letGo && held && !plan.isStopping()) { // so it doesn't push against that any longer
                plan.begin(position, 0);
                motion.reset(time, position);
                motion.unknown = usualLoad;
                hold = kG * gravityShape() - usualLoad;
                speedAhead = extra = 0;
            }
            plan.go(letGo ? 0 : manual * share * fullSpeed(Math.signum(manual), hold, battery));
            goal = plan.restingPlace();
        }
        dt = Math.min(dt, 0.1);
        if (!tuned && stiffness >= 0) rate = Math.min(rateOf(stiffness), 1 / (0.02 + motor.delay + loopTime)); // more would shake it
        double spring = spring(), spare = spare(battery);
        double fastest = byHand && !speedWritten ? Double.MAX_VALUE : topSpeed;
        double hardest = Math.max(accel, Math.min(brakes, 0.7 * (spare - Math.abs(hold)) / motor.kA));
        plan.limits(min - past(min), max + past(max), unsure() > 0 ? Math.min(careful(), fastest) : fastest, hardest);
        plan.motor(spare - hold, spare + hold, motor.kV, motor.kA);
        double planned = plan.speed;
        boolean waits = plan.waitFor(motion.soon, motion.soonSpeed, Math.max(3, spare - Math.abs(hold)) / spring);
        speedAhead += plan.speed - planned; // it is no push when the plan has to begin at another speed
        double leans = GOES_ON / spring;
        if (letsGo(waits, leans)) {
            plan.beginAgain(motion.soon, motion.soonSpeed);
            speedAhead = plan.speed;
            hold += load - usualLoad;
            motion.unknown = usualLoad; // what it pushed against was not its load
            extra = 0;
            rests = false;
        }
        if ((held || searches && plan.isAtRest()) && findsItsEnd()) {
            hold = kG * gravityShape();
            rests = false;
        }
        if (rests && asks()) {
            send(silent ? hold : -Math.signum(goal - position) * (Math.abs(hold) + ASKS), battery);
            return;
        }
        if (rests && !held) {
            plan.beginAgain(motion.soon, motion.soonSpeed);
            speedAhead = plan.speed;
            extra = 0;
            rests = false;
        }
        if (rests) { // it only leans on what blocks it
            left = goal - position;
            plan.beginAgain(position + Math.signum(left) * Math.min(Math.abs(left), leans), 0);
            speedAhead = extra = 0;
        } else {
            plan.advance(dt);
        }
        double pushing = rests ? 0 : plannedPush(dt);
        if (blind && plan.isAtRest() && motion.soonSpeed == 0 && Math.abs(plan.position - motion.soon) < tolerance) {
            extra = 0;
            send(hold, battery); // in the middle of what its friction can hold, because nobody would see it creep away
            return;
        }
        // Correct like a spring and damper that fit the model. This power works for a whole loop, and all the time it changes what is
        // wrong. So it is the one that corrects like that on average, and not one that only fits its first moment.
        double damper = Math.max(2 * rate * motor.kA, ownDamping()), half = (servos ? Math.max(FRAME, loopTime) : loopTime) / 2;
        double slower = plan.speed - pushing * half - motion.soonSpeed; // than planned, when the power begins to work
        double behind = plan.position - (plan.speed - pushing * half / 2) * half - motion.soon + slower * half; // in the middle
        double faster = (spring * behind + damper * slower) / (motor.kA + damper * half + spring * half * half / 2);
        double willMove = plan.speed - slower + faster * half;
        double friction = plan.speed != 0 ? Math.signum(plan.speed) : Math.max(-1, Math.min(1, behind / (0.2 * tolerance)));
        if (!rests) learnExtra(spring, dt);
        drive(motor.voltsFor(motor.kA * (pushing + faster) + 0.9 * motor.kS * friction + hold + extra, willMove), battery, willMove);
        if (shaking.shakes(power, time) && !tuned) beginsFromScratch();
    }

    /**
     * Something may hold it, although it is pushed harder and harder. In the moment that lets go, this returns true. Then the way to the goal
     * has to begin anew, or it would jump there.
     *
     * @param waits whether all of its power does not bring it to where the plan is
     * @param leans how far off it is when it only leans on what blocks it
     */
    private boolean letsGo(boolean waits, double leans) {
        double moved = Math.abs(position - heldAt), tick = oneTick();
        boolean free = false, springsBack = !byHand && !slips && isBlocked() && moved < springs() && (position - heldAt) * (goal - position) < 0;
        if (moved < 1.5 * tick || springsBack) {
            heldLast = time;
        } else if (moved > 2.5 * tick || time - heldLast > 0.1) {
            // When it only creeps on, it still has to push as hard as before.
            free = held && moved > 0.05 * topSpeed * (time - heldLast) && pushesHard();
            if (isBlocked() && (position - heldAt) * (plan.position - position) < 0) slips = true;
            heldAt = position;
            heldLast = time;
            if (moved > 2.5 * tick) {
                if (!free) usualLoad += (1 - Math.exp((heldSince - time) / FORGETS)) * (motion.unknown - usualLoad);
                heldSince = triesSince = time;
            }
        }
        boolean blocked = isBlocked();
        double off = Math.abs((blocked ? goal : plan.position) - position);
        held = time - heldSince > 0.1 && (waits || off > (blocked ? Math.min(tolerance, leans) : tolerance));
        if (held) triedLast = time;
        else if (time - triedLast > 0.15) triesSince = time;
        boolean shouldBeThere = motion.missing() > Math.abs(goal - position) + 2 * tolerance;
        if (servos && tuned && held && shouldBeThere && time - triesSince > SERVOS_MAY) triesSince = Math.min(triesSince, time - SERVOS_GIVE_UP);
        if (held || free) motion.isHeld();
        return free;
    }

    /** How far it may spring back once it pushes with less power, see {@link #SPRINGS}. */
    private double springs() {
        return Math.max(SPRINGS * tolerance, max - min < 1e6 ? (servos ? SERVOS_SPRING : SPRINGS_SHARE) * (max - min) : 0);
    }

    /** Volts for moving, after friction had its share and with a little left to correct mistakes. */
    private double spare(double battery) {
        return 0.95 * battery - motor.kS - 0.5;
    }

    /** How fast full power moves it this way, in units per second. A load that helps on the way down doesn't make it faster. */
    private double fullSpeed(double way, double hold, double battery) {
        return Math.max(0.1 * battery, 0.92 * battery - Math.max(0, motor.kS + way * hold)) / motor.kV;
    }

    /** Sends power that pushes it like these volts would, also when that means to brake gently. */
    private void drive(double volts, double battery, double willMove) {
        if (!listens()) send(power * battery, battery);
        else send(motor.brakesItself ? volts : driver.power(volts, motor.kV * willMove, battery) * battery, battery);
    }

    /** Whether it hears of a new power by now. */
    private boolean listens() {
        if (servos && time - toldAt < FRAME) return false;
        toldAt = time;
        return true;
    }

    /** Stuck just short of the goal? Then push a little harder, bit by bit, until it gets there. */
    private void learnExtra(double spring, double dt) {
        double missing = plan.position - position;
        if (!plan.isAtRest()) {
            extra *= Math.exp(-5 * dt);
        } else if (missing * extra < 0) {
            extra = 0; // it went past, so that was too much
        } else if (Math.abs(missing) > 0.5 * tolerance && Math.abs(speed) < tolerance) {
            double harder = 3 * spring * missing; // volts per second
            if (!tuned) harder = Math.signum(missing) * Math.max(1.5, Math.abs(harder)); // it gets there, however wrong the guesses are
            extra = Math.max(-2, Math.min(2, extra + harder * dt));
        }
    }

    /** The acceleration the plan asks for, averaged over the time this power will be in charge. */
    private double plannedPush(double dt) {
        double last = speedAhead;
        ahead.copy(plan);
        ahead.advance(loopTime / 2);
        speedAhead = ahead.speed;
        return dt > 0 ? (speedAhead - last) / dt : 0;
    }

    /** The battery's, or 12 for servos. Their hub gives them the same volts from a full battery and an empty one. */
    private double voltage() {
        return servos ? 12 : Math.max(8, devices.voltage());
    }

    private void send(double volts, double batteryNow) {
        if (goesByItself()) return;
        battery = batteryNow;
        double p = power = Double.isNaN(volts) ? 0 : Math.max(-1, Math.min(1, volts / battery));
        if (isSetUp() && !away) motion.sent(time, p * battery, kG * gravityShape() + extra);
        for (int i = 0; i < motors.length; i++) {
            boolean on = !tuningNow || testMotor < 0 || testMotor == i;
            double its = !on ? 0 : powerFlipped[i] ? -p : p;
            motors[i].setPower(servos ? full * its : its);
        }
    }

    // ---- For the tuner ---------------------------------------------------------------------------------

    void beginTuning() {
        tuningNow = true;
        testVolts = 0;
        testMotor = -1;
        holding = byHand = false;
        for (int i = 0; i < motors.length; i++) {
            powerFlipped[i] = false;
            motors[i].setReversed(false);
            motors[i].setBrake(false); // so it can be moved by hand
        }
        reversed = false;
        Arrays.fill(opposed, false);
        full = 1;
        zero = Double.NaN;
    }

    void endTuning() {
        tuningNow = false;
        testMotor = -1;
        holding = false;
        send(0, 12);
    }

    double ticks() {
        return motors[0].ticks();
    }

    /** Writes down what the last loop read and then sent. */
    void record(MotorFit fit) {
        boolean arm = gravityTurns && !"turret".equals(shape);
        double angle = Math.toRadians(position);
        if (motors[0].readOnTime()) {
            fit.read(motors[0].readAt(), position, arm ? Math.cos(angle) : gravityShape(), arm ? Math.sin(angle) : 0);
        }
        fit.sent(time, testedVolts());
    }

    /** Positions follow from here on. If the encoder counts down when it should count up, turn it around. */
    void useGeometry(double newUnit, double newZero, double low, double high, double newStart) {
        if (newUnit < 0) {
            reversed = true;
            for (MotorIO each : motors) each.setReversed(true);
            newUnit = -newUnit;
            newZero = -newZero;
        }
        for (MotorIO each : motors) each.setBrake(true);
        ticksPerUnit = newUnit;
        zeroTicks = newZero;
        if (motors[0].turn() > 0) zero = newZero;
        stoodAt = 0;
        min = low;
        max = high;
        start = newStart + 0.0; // so that -0.0 becomes 0.0
        position = (motors[0].ticks() - zeroTicks) / unit();
        changed();
    }

    void flipPower(int motor) {
        powerFlipped[motor] = !powerFlipped[motor];
    }

    /** @param motor the only one that is on, or -1 for all of them */
    void testOnly(int motor) {
        testMotor = motor;
        if (!servos) return;
        for (int i = 0; i < motors.length; i++) motors[i].setBrake(motor < 0 || motor == i); // the others would hold it with all of their gears
    }

    void testVolts(double volts) {
        testVolts = volts;
        if (!Double.isNaN(volts)) holding = false;
    }

    double testedVolts() {
        double battery = voltage();
        return Math.max(-battery, Math.min(battery, testVolts));
    }

    double gravityShape(double at) {
        return "turret".equals(shape) ? 0 : gravityTurns ? Math.cos(Math.toRadians(at + tilt)) : 1;
    }

    double gravityVolts() {
        return kG * gravityShape();
    }

    /** True if servos turn it. */
    boolean hasServos() {
        return servos;
    }

    /** From this power on, its servos turn as fast as they can. */
    void useFull(double from) {
        full = from;
    }

    void useModel(MotorFit fit) {
        kG = fit.kG;
        tilt = fit.tilt;
        motor.kS = fit.kS;
        motor.kV = fit.kV;
        motor.kA = fit.kA;
        motor.loss = fit.loss;
        motor.delay = fit.delay;
        motor.brakesItself = fit.brakesItself;
        tuned = true;
        pulls = usualPulls();
        motion.knowsWeight();
        motion.knowsSpeed();
        motion.reset(time, position);
        if (rate <= 0) rate = 6;
    }

    /** Its servos go to their places by themselves. This is where its ends are, where it begins before a match, and where it is now. */
    void useServos(double low, double high, double newStart, double now) {
        min = low;
        max = high;
        start = newStart + 0.0; // so that -0.0 becomes 0.0
        tuned = true;
        isAt(now);
    }

    void useLimits(double fastest, double acceleration) {
        topSpeed = fastest;
        accel = acceleration;
    }

    /** Starts and stops more softly, for a mechanism that swings past its goal. */
    void gentler() {
        topSpeed *= 0.9;
        accel *= 0.7;
    }

    /** How quickly errors fade, per second. */
    void useStiffness(double newRate) {
        rate = newRate;
    }

    double stiffnessRate() {
        return rate;
    }

    double topSpeed() {
        return topSpeed;
    }

    double acceleration() {
        return accel;
    }

    /** The speed that the motor just reaches with a good battery, where gravity pulls hardest against it. */
    double fastest() {
        return (spare(12) - Math.abs(kG)) / motor.kV;
    }

    /** How long a move takes with these limits. */
    double secondsFor(double from, double to, double fastest, double acceleration) {
        ahead.limits(Math.min(from, to), Math.max(from, to), fastest, acceleration);
        double volts = spare(12), seconds = 0;
        ahead.motor(volts - Math.abs(kG), volts - Math.abs(kG), motor.kV, motor.kA);
        ahead.begin(from, 0);
        for (ahead.goTo(to, 0); !ahead.isAtRest() && seconds < 60; seconds += 0.01) ahead.advance(0.01);
        return seconds;
    }

    /** An encoder of its own may tremble while nothing moves. It then seems to be this fast, in units per second. */
    double trembles() {
        return encoderName == null ? 0 : 60 * oneTick();
    }

    double oneTick() {
        return Math.abs(1 / unit());
    }

    double closeEnough() {
        return Math.max(tolerance, 2 * oneTick());
    }

    int motorCount() {
        return motors.length;
    }

    String motorName(int i) {
        return names[i];
    }

    /** What it is: a "lift", an "arm" or a "turret". */
    public String shape() {
        return shape != null ? shape : gravityTurns ? "arm" : "lift";
    }

    Map<String, Double> measured() {
        Map<String, Double> t = new LinkedHashMap<>();
        if (goesByItself()) {
            places.write(t);
            writeRange(t);
            return t;
        }
        t.put("reversed", reversed ? 1.0 : 0.0);
        for (int i = 0; i < names.length; i++) t.put("flip" + i, powerFlipped[i] ? 1.0 : 0.0);
        t.put("ticksPerUnit", ticksPerUnit);
        if (servos) t.put("full", full);
        if (encoderName != null) t.put("own", 1.0);
        if (!Double.isNaN(zero)) t.put("zero", zero);
        writeRange(t);
        t.put("kS", motor.kS);
        t.put("kG", kG);
        t.put("tilt", tilt);
        t.put("kV", motor.kV);
        t.put("kA", motor.kA);
        t.put("loss", motor.loss);
        t.put("delay", motor.delay);
        if (motor.brakesItself) t.put("brakes", 1.0);
        t.put("rate", rate);
        return t;
    }

    private void writeRange(Map<String, Double> t) {
        t.put("start", start);
        t.put("low", min);
        t.put("high", max);
        t.put("topSpeed", topSpeed);
        t.put("acceleration", accel);
    }

    // ---- For the simulator --------------------------------------------------------------------------------

    /** Names of its motors or servos in the robot configuration. */
    public String[] motorNames() {
        return names.clone();
    }

    /** How often its encoder has suddenly said something else, see {@link EncoderIO#jumps}. */
    int jumps() {
        return motors.length == 0 ? 0 : motors[0].jumps();
    }

    /** The name of its encoder in the robot configuration if that is not the one of its motor, otherwise null. */
    public String encoderName() {
        return encoderName;
    }

    /** False if its servos go to a place by themselves. Then nobody can see where it really is. */
    public boolean hasEncoder() {
        return !goesByItself();
    }

    /** Stands in for the tuner in the simulator, so that a mechanism nobody has tuned yet still moves. */
    public void guessNumbers() {
        if (isSetUp()) return;
        boolean lift = shape().equals("lift"), arm = shape().equals("arm");
        if (!limitsWritten) {
            min = lift ? 0 : arm ? -30 : -150;
            max = lift ? 26 : arm ? 120 : 150;
        }
        if (goesByItself()) {
            for (int i = 0; i < names.length; i++) places.goes(i, min, max);
            beginsByItself();
            return;
        }
        ticksPerUnit = lift ? 100 : 6;
        if (gravity == 0 && !shape().equals("turret")) gravity = 0.1;
        guess();
        if (!speedWritten) { // about as fast as after the tuner
            topSpeed = share * (lift ? 22 : 240);
            accel = share * (lift ? 130 : 900);
        }
    }

    /**
     * Sets up simulated motors that suit it. Once it is tuned, they are as fast and have as much to carry as the real ones.
     *
     * @param own its encoder if that does not belong to the first motor, otherwise null
     */
    public void match(SimMotor[] sim, SimEncoder own) {
        SimMotor first = sim[0];
        double usual = "lift".equals(shape()) ? LIFTS : TURNS;
        first.mountedBackward = reversed;
        first.countsBackward = own == null && ticksPerUnit < 0;
        if (own != null) {
            first.mountedBackward = reversed != (opposed[0] != powerFlipped[0]);
            own.countsBackward = direction() < 0 != ticksPerUnit < 0;
            own.sitsOn(first);
            if (isSetUp()) first.freeSpeed = usual * Math.abs(unit());
        }
        for (int i = 1; i < sim.length; i++) sim[i].joinShaft(first, reversed != (opposed[i] != powerFlipped[i]));
        double size = isSetUp() ? Math.abs(unit()) : first.freeSpeed / usual;
        first.lowestTicks = (Math.max(min, "lift".equals(shape()) ? 0 : -200) - start) * size;
        first.highestTicks = (Math.min(max, "lift".equals(shape()) ? 30 : 200) - start) * size;
        first.pull = tuned ? kG / 12 : gravity != 0 ? gravity : "turret".equals(shape()) ? 0 : 0.08;
        first.friction = 0.03;
        if (gravityTurns) first.turnsLikeAnArm(size, start + tilt);
        if (tuned) motor.match(sim, size);
        if (servos) for (SimMotor each : sim) each.fullAt = full;
    }

    /** Moves the first of these motors to where the last program has left the mechanism. */
    public void leaveWhereItWas(SimMotor sim) {
        if (before == null || !isSetUp() || goesByItself()) return;
        sim.moveTo((before.position - start) * Math.abs(unit()));
        before.ticks = rawTicks();
    }

    @Override
    protected void stop() {
        holding = byHand = false;
        send(0, 12);
    }

    /** It holds where it is. If it was following something, that has come to rest as well. */
    @Override
    protected void letGo() {
        if (byHand && !homing) manual = 0;
        if (follows) aim(isSetUp() ? plan.restingPlace() : goal, 0);
    }

    @Override
    protected void panel(Panel all) {
        double low = Math.max(min, -1e5), high = Math.min(max, 1e5);
        if (!isSetUp()) return;
        Panel panel = tuned ? all.measured() : all;
        panel.slider("Go to", low, high, () -> goal, this::aim);
        // Nothing here may change by itself, because "Save" would keep that. And it finds out by itself how fast and how heavy it is.
        if (tuned || speedWritten || goesByItself()) {
            panel.number("Top speed", "Units per second", topSpeed * 0.05, topSpeed * 4, () -> topSpeed, v -> topSpeed = v)
                    .number("Acceleration", "Units per second squared", accel * 0.05, accel * 4, () -> accel, v -> accel = v);
        } else {
            panel.number("Speed", "0.5 is half as fast as it could be", 0.05, 1, () -> share, this::speed);
        }
        panel.number("Arrived within", "How close counts as there", tolerance * 0.1, tolerance * 5, () -> tolerance, v -> tolerance = v);
        if (goesByItself()) return;
        if (tuned) {
            panel.number("Gravity volts", "Volts that just hold it up", kG - 2, kG + 2, () -> kG, v -> kG = v);
        } else {
            panel.number("Gravity power", "Power that just holds it up", 0, 0.6, () -> kG / 12, v -> kG = 12 * (gravity = v));
        }
        if (!tuned && stiffness >= 0) { // the same number as in the code
            panel.number("Stiffness", "Power per unit of error", 0, 5 * Math.max(0.01, stiffness), () -> stiffness, v -> stiffness = v);
        } else {
            panel.number("Stiffness", "Higher corrects harder. Lower it if it shakes", 1, 40, () -> rate, v -> rate = v);
        }
    }

    @Override
    protected void view(View view) {
        view.kind = shape();
        view.value = position;
        view.goal = holding ? goal : Double.NaN;
        view.power = power;
        view.low = Math.max(min, -1e5);
        view.high = Math.min(max, 1e5);
        view.ready = atGoal();
    }

    @Override
    public double load() {
        double back = isSetUp() ? motor.kV * speed : 0;
        return motors.length * Math.max(0, power * MotorDriver.push(power, battery, back));
    }

    @Override
    public String status() {
        if (!isSetUp()) return "NOT SET UP. Run Lodestar 5: Tune Mechanisms";
        if (silent) return "its encoder does not count";
        return String.format(Locale.US, "%.1f, goal %.1f", position, goal);
    }
}
