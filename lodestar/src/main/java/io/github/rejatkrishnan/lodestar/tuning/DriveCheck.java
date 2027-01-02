package io.github.rejatkrishnan.lodestar.tuning;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.RobotCalibration;
import io.github.rejatkrishnan.lodestar.control.Drivetrain;
import io.github.rejatkrishnan.lodestar.localization.DriveWheels;
import io.github.rejatkrishnan.lodestar.localization.StandIn;
import io.github.rejatkrishnan.lodestar.mechanism.TuningConsole;
import java.util.ArrayList;
import java.util.Collection;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.function.DoubleSupplier;

/**
 * Turns one drive wheel after the other, to find out which of their cables are loose or in the wrong place. The robot stands on something, so that
 * its wheels turn freely.
 *
 * <p>The encoders say which motor has turned, and which way. Somebody watches, because a wheel may be loose on its shaft, and because many robots
 * with odometry wheels don't have the cables of these encoders plugged in.
 *
 * <p>If one motor turns all wheels on a side, each side counts as one wheel here.
 */
final class DriveCheck {
    private static final String TITLE = "DRIVE WHEELS";
    private static final String[] WHEELS = {"front left", "front right", "back left", "back right"}, SIDES = {"left", "right"};

    /** The power that turns a wheel, and the most that it gets if something holds it, such as the floor. */
    private static final double POWER = 0.35, MOST = 0.7;

    /** Seconds that each wheel turns one way, and after which it turns evenly. */
    private static final double TURNS = 0.5, EVEN = 0.25;

    /** If something holds it, it gets so much more power per second after that, and turns for so many seconds at most. */
    private static final double HARDER = 0.7, LONGEST = 1;

    /** An encoder that has counted less than this has not turned. */
    private static final double FEW_TICKS = 10;

    /** Usual motors count about 900 ticks per second with this power. Something holds a wheel with less than this. */
    private static final double CREEPS = 300;

    /** Without its encoder, a wheel is held if its motor draws this share of what it does when it can't turn. That is so many amps for each volt. */
    private static final double HELD = 0.6, AMPS = 0.7;

    /** A wheel that turns with less than this share of the others' speed rubs somewhere, and with less than that one it hardly turns. */
    private static final double SLOW = 0.7, HARDLY = 0.1;

    /** If one wheel turns the robot by this much, in radians, or another wheel by this share of its own way, the robot stands on the floor. */
    private static final double TURNS_ROBOT = Math.toRadians(1.5), TURNS_OTHER = 0.1;

    /** It waits until the wheels count less than this in so many seconds, but no longer than that. */
    private static final double STILL = 3, FOR = 0.15, WAITS = 2;

    /** A wheel that a belt turns along counts less than so many times as much as the one that has the power. */
    private static final double BELT = 2;

    private static final String BOTH = " If a belt or a chain connects the two on one side, both turn.";

    /** What somebody has seen a wheel do. */
    private enum Seen { FORWARD, BACKWARD, ANOTHER, NOTHING }

    /** What has happened while one wheel had power, first forward and then backward. */
    private final class Turned {
        final double[] counted = new double[motors]; // by each encoder, forward and backward together
        double ahead; // the same by its own encoder while it had power forward, and less than 0 if that counted down
        double speed = Double.MAX_VALUE; // of its own encoder once it turned evenly, the slower one of both ways
        double power; // that it had at the end
        boolean held; // so that it could not turn

        /** The encoder that has counted most, or -1 if none has. */
        int by(int wheel) {
            int its = wheel;
            for (int i = 0; i < motors; i++) if (counted[i] > counted[its] * (canTurn(wheel, i) ? BELT : 1)) its = i;
            return counted[its] < FEW_TICKS ? -1 : its;
        }
    }

    private final TuningConsole console;
    private final Drivetrain wheels;
    private final DoubleSupplier[] encoders; // or null
    private final DoubleSupplier gyro; // or null
    private final String[] names;
    private final DriveWheels known; // how the encoders have counted when the robot was tuned, or null
    private final boolean tuned, needsEncoders;
    private final boolean plain; // it has plain wheels instead of mecanum wheels
    private final int motors; // that drive it: four, or one for each side

    private final Turned[] turned;
    private final Seen[] seen;
    private final List<String> hints = new ArrayList<>();

    /**
     * @param console its loop reads the hubs, and nothing else moves the wheels meanwhile
     * @param needsEncoders true if the robot finds out where it is with the encoders of these motors
     */
    DriveCheck(LodestarRobot robot, TuningConsole console, boolean needsEncoders) {
        this.console = console;
        this.needsEncoders = needsEncoders;
        RobotCalibration calibration = robot.calibration();
        names = robot.motorNames();
        tuned = calibration.tuned;
        known = calibration.pods.driveWheels;
        wheels = robot.drive.wheels();
        encoders = robot.drive.odometry() instanceof StandIn ? ((StandIn) robot.drive.odometry()).driveEncoders() : null;
        gyro = robot.hardware().gyro();
        plain = robot.hasPlainWheels();
        motors = names[0].equals(names[2]) && names[1].equals(names[3]) ? 2 : 4;
        turned = new Turned[motors];
        seen = new Seen[motors];
    }

    /** Asks before anything moves, and then checks all of them. Returns what is wrong, which is nothing if all is well. */
    Collection<String> run() {
        String order = motors == 2 ? "The left side turns, and then the right one."
                : "They turn one after the other: front left, front right, back left, back right." + (plain ? BOTH : "");
        console.announce(TITLE, order,
                tuned ? "Each turns FORWARD first, and then backward. Watch them, and keep hands away." : "Watch them, and keep hands away.");
        try {
            while (!turnAll()) {
                if (console.ask(TITLE, "", "The robot stands on the floor, or its wheels touch something. Put it on a box or on blocks, so that all"
                        + (plain ? " of them" : " four") + " turn freely.", "", "A: start again", "B: leave this out")) continue;
                throw new TuningConsole.Skipped("the robot stood on the floor");
            }
            boolean right = motors == 2 ? console.ask(TITLE, "", "Did both sides turn, one after the other?",
                            "First the left one, then the right one" + (tuned ? ", and each FORWARD first?" : "?"), "", "A: yes", "B: no")
                    : console.ask(TITLE, "", "Did all four wheels turn, one after the other?",
                            "Front left, front right, back left, back right" + (tuned ? ", and each FORWARD first?" : "?"), "", "A: yes", "B: no");
            for (int i = 0; i < motors; i++) seen[i] = right && canBeRight(i) ? Seen.FORWARD : look(i);
        } finally {
            wheels.setPowers(0, 0, 0, 0);
        }
        return problems();
    }

    /** What is no problem, but good to know. */
    List<String> hints() {
        return hints;
    }

    /** What to say when nothing is wrong. */
    String result() {
        return motors == 2 ? "both sides turn" : "all four turn";
    }

    /** True if the motor of one wheel may turn that other one, too, because a belt or a chain connects them. */
    private boolean canTurn(int wheel, int other) {
        return plain && other != wheel && other % 2 == wheel % 2;
    }

    // ---- Turning them -----------------------------------------------------------------------------------------

    /** Turns one after the other. Stops and returns false as soon as that moves the robot. */
    private boolean turnAll() {
        for (int i = 0; i < motors; i++) {
            turned[i] = new Turned();
            boolean free = turn(i, 1) && turn(i, -1);
            stop();
            if (!free) return false;
        }
        return true;
    }

    private double[] ticks() {
        double[] all = new double[motors];
        for (int i = 0; encoders != null && i < motors; i++) {
            double ticks = encoders[i].getAsDouble();
            all[i] = Double.isNaN(ticks) ? 0 : ticks;
        }
        return all;
    }

    private double heading() {
        return gyro == null ? Double.NaN : gyro.getAsDouble();
    }

    private void push(int wheel, double power) {
        double[] p = new double[4];
        for (int i = wheel; i < 4; i += motors) p[i] = power;
        wheels.setPowers(p[0], p[1], p[2], p[3]);
    }

    /** Waits until no wheel rolls any more, so that nobody takes it for the next one. */
    private void stop() {
        wheels.setPowers(0, 0, 0, 0);
        double began = console.seconds();
        double[] before;
        do {
            before = ticks();
            console.show(FOR, TITLE, "", "Watch them.");
        } while (most(ticks(), before) >= STILL && console.seconds() - began < WAITS);
    }

    /** Turns a wheel for a moment. If something holds it, it pushes harder and harder. Returns false if the robot stands on the floor. */
    private boolean turn(int wheel, int way) {
        String[] lines = {TITLE, "", "Now: " + place(wheel) + (!tuned ? "" : way > 0 ? ", FORWARD" : ", backward"), "", "Keep hands away."};
        double began = console.seconds(), since = 0, evenAt = LONGEST, speed = 0, power = POWER, faced = heading();
        double[] before = ticks(), now = before, even = before;
        boolean held = false;
        while (since < TURNS || held && since < LONGEST) {
            push(wheel, way * power);
            console.loop(lines);
            now = ticks();
            if (Math.abs(heading() - faced) > TURNS_ROBOT || turnsAnother(wheel, now, before)) return false;
            since = console.seconds() - began;
            if (since < TURNS) {
                if (since > evenAt) {
                    speed = most(now, even) / (since - evenAt);
                } else if (since >= EVEN) {
                    even = now;
                    evenAt = since;
                }
                continue;
            }
            held = most(now, before) >= FEW_TICKS ? speed < CREEPS : wheels.amps(wheel) > HELD * AMPS * power * power * wheels.voltage();
            if (held) power = Math.min(MOST, POWER + HARDER * (since - TURNS));
        }
        Turned its = turned[wheel];
        for (int i = 0; i < motors; i++) its.counted[i] += Math.abs(now[i] - before[i]);
        int by = its.by(wheel);
        if (way > 0 && by >= 0) its.ahead = now[by] - before[by];
        its.speed = Math.min(its.speed, speed);
        its.power = power;
        its.held |= held;
        return true;
    }

    /** True if more than one of the encoders has counted. Wheels on one side count as one if a belt may connect them. */
    private boolean turnsAnother(int wheel, double[] now, double[] before) {
        double enough = Math.max(FEW_TICKS, TURNS_OTHER * most(now, before));
        int turn = 0;
        for (int i = 0; i < motors; i++) {
            boolean counts = Math.abs(now[i] - before[i]) >= enough;
            if (counts && !(i >= 2 && canTurn(i, i - 2) && Math.abs(now[i - 2] - before[i - 2]) >= enough)) turn++;
        }
        return turn > 1;
    }

    private static double most(double[] now, double[] before) {
        double most = 0;
        for (int i = 0; i < now.length; i++) most = Math.max(most, Math.abs(now[i] - before[i]));
        return most;
    }

    private boolean countsTheOtherWay(int wheel) {
        return known != null && turned[wheel].ahead < 0 != known.reversed[wheel];
    }

    /** False if an encoder says that something else has happened, which somebody may have overlooked. Then it is worth a closer look. */
    private boolean canBeRight(int wheel) {
        int its = turned[wheel].by(wheel);
        return its < 0 || its == wheel && !countsTheOtherWay(wheel);
    }

    /** Turns a wheel until somebody has said what it does. */
    private Seen look(int wheel) {
        String its = place(wheel).toUpperCase(Locale.US) + (motors == 2 ? " side" : " wheel");
        String[] lines = {TITLE, "", "Now only the " + its + " should turn" + (tuned ? " FORWARD" : "") + ". What do you see?",
                plain && motors == 4 ? BOTH.trim() : "", "A: it does", tuned ? "D-pad down: it turns backward" : "",
                "D-pad right: " + (motors == 2 ? "the other side" : "another wheel") + " turns", "D-pad left: none turns"};
        try {
            while (true) {
                push(wheel, turned[wheel].power);
                TuningConsole.Keys k = console.loop(lines);
                if (k.yes) return Seen.FORWARD;
                if (k.down && tuned) return Seen.BACKWARD;
                if (k.right) return Seen.ANOTHER;
                if (k.left) return Seen.NOTHING;
            }
        } finally {
            wheels.setPowers(0, 0, 0, 0);
        }
    }

    // ---- What that says ------------------------------------------------------------------------------------------

    private String place(int wheel) {
        return motors == 2 ? SIDES[wheel] : WHEELS[wheel];
    }

    private String motor(int wheel) {
        return place(wheel) + " drive motor (\"" + names[wheel] + "\")";
    }

    private Collection<String> problems() {
        Collection<String> all = new LinkedHashSet<>(); // two wheels may have the same one
        int silent = 0;
        for (int i = 0; i < motors; i++) if (turned[i].by(i) < 0) silent++;
        boolean none = silent == motors;
        for (int i = 0; i < motors; i++) {
            String problem = problem(i, none);
            if (problem != null) all.add(problem);
        }
        if (none && (known != null || needsEncoders)) {
            all.add("The encoders of the drive motors don't count" + (needsEncoders ? ", and the odometry goes by them"
                    : ". They did when the robot was tuned") + ". Check their thin cables.");
        } else if (none) {
            hints.add("The encoders of the drive motors are not plugged in. If they were, the robot could go on when its odometry fails.");
        }
        return all;
    }

    /** What is wrong with a wheel, or null. */
    private String problem(int wheel, boolean noEncoders) {
        int its = turned[wheel].by(wheel);
        boolean two = motors == 2;
        switch (seen[wheel]) {
            case NOTHING:
                if (its == wheel) return "The " + motor(wheel) + " turns, but its wheel" + (two ? "s don't. Check its belt or chain, and tighten the"
                        + " screws that hold them." : " doesn't. Tighten the screws that hold it.");
                if (its >= 0) break; // another wheel turns, and nobody has seen it
                if (turned[wheel].held) return "Something blocks the " + place(wheel) + (two ? " side" : " wheel")
                        + ". Its motor pushes, but can't turn it.";
                return "The " + motor(wheel) + " does nothing. Check its cable.";
            case BACKWARD:
                return "The " + motor(wheel) + " turns the wrong way. Exchange the red and the black wire of its cable, or run"
                        + " \"Lodestar 1: Auto Tune\" again.";
            case ANOTHER:
                if (its >= 0 && its != wheel) break;
                return "When the " + motor(wheel) + " gets power, " + (two ? "the other side turns. The two" : "another wheel turns. Two")
                        + " drive motors have each other's cables.";
            default:
                break;
        }
        // If a belt turns the other wheel on this side along, the encoder of that one counts, and it does so for its own motor, too.
        boolean belt = its >= 0 && canTurn(wheel, its) && turned[its].by(its) == its;
        if (its < 0 || belt) return noEncoders ? null : "The encoder of the " + motor(wheel) + " doesn't count. Check its thin cable.";
        if (its != wheel) return exchanged(wheel, its, seen[wheel] == Seen.FORWARD ? "thin encoder cables" : "cables");
        if (countsTheOtherWay(wheel)) {
            return "The encoder of the " + motor(wheel) + " counts the other way than when the robot was tuned. Run \"Lodestar 1: Auto Tune\" again.";
        }
        double speed = turned[wheel].speed, usual = othersSpeed(wheel);
        if (speed >= SLOW * usual) return null;
        return "The " + place(wheel) + (two ? " side " : " wheel ") + (speed < HARDLY * usual ? "hardly turns"
                : String.format(Locale.US, "turns only %.0f%% as fast as the other%s", 100 * speed / usual, two ? "" : "s"))
                + ". Something rubs there, or its motor is worn out.";
    }

    private String exchanged(int wheel, int other, String what) {
        int first = Math.min(wheel, other), second = Math.max(wheel, other);
        return "The " + motor(first) + " and the " + motor(second) + " have each other's " + what + ". Exchange them.";
    }

    /** The speed of the one in the middle of the other three, or that of the other side. */
    private double othersSpeed(int wheel) {
        if (motors == 2) return turned[1 - wheel].speed;
        double sum = 0, most = 0, least = Double.MAX_VALUE;
        for (int i = 0; i < 4; i++) {
            if (i == wheel) continue;
            sum += turned[i].speed;
            most = Math.max(most, turned[i].speed);
            least = Math.min(least, turned[i].speed);
        }
        return sum - most - least;
    }
}
