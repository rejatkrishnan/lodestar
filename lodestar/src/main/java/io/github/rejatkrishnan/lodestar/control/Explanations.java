package io.github.rejatkrishnan.lodestar.control;

import io.github.rejatkrishnan.lodestar.control.Explanation.Kind;
import io.github.rejatkrishnan.lodestar.localization.DriveWheelOdometry;
import io.github.rejatkrishnan.lodestar.localization.DriveWheels;
import io.github.rejatkrishnan.lodestar.localization.PodCalibration;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/** Collects everything that may be different on a robot from how it was in Auto Tune, and what the drivers should hear about it. */
final class Explanations {
    private static final String[] MOTORS = {"fl", "fr", "bl", "br"}, SIDES = {"left", "right"}, THREE = {"left", "right", "strafe"};
    private static final String AGAIN = ", or run \"Lodestar 1: Auto Tune\" again.";

    /**
     * What speaks against each of them from the start, in points. Two cables that have changed places count once, and those that take two
     * or three such exchanges count as often. A motor may turn the other way round because its two wires have changed places. An odometry
     * wheel only counts backward if somebody has turned it around.
     */
    private static final double DEAD = 1, HELD = 1, STUCK = 1, EXCHANGED = 1, TURNED = 2, BACKWARD = 3;

    /**
     * A robot that goes by the encoders of its drive motors can only make up for so many exchanges. It can't see which side is its front, so
     * for each mix-up of motors and encoders there are seven others that look nearly the same, as if the robot were turned around or its
     * own mirror image. If one exchange explains everything, those take three or more, except for one that a gentle push can rule out. But
     * for all that take two or three, there is another one that takes no more.
     */
    private static final int SURE = 1;

    /** See {@link #tellsInTurns}, in inches. The second one is for rubber wheels at both ends, which slide most. */
    private static final double FAR = 3, FAR_IF_IT_SLIDES = 8;

    private final Explanation.Workshop shop;
    private final DriveModel model;
    private final PodCalibration pods;
    private final List<Explanation> all = new ArrayList<>();

    private Explanations(Explanation.Workshop shop, PodCalibration pods) {
        this.shop = shop;
        this.pods = pods;
        model = shop.model;
    }

    /**
     * All that may be true. The first one is that nothing has changed.
     *
     * @param reversed which of the drive motors run in reverse
     * @param wheels how many odometry wheels there are, 0 for a sensor that looks at the floor, or 4 for the encoders of the drive motors
     * @param gyro whether the hub's gyro can tell how the robot turns
     */
    static List<Explanation> of(Explanation.Workshop shop, boolean[] reversed, int wheels, PodCalibration pods, boolean gyro) {
        Explanations e = new Explanations(shop, pods);
        boolean byEncoders = wheels == 4, plain = shop.model.plain;
        if (plain) e.sides(reversed, byEncoders);
        else e.cables(reversed, byEncoders ? SURE : 3);
        for (int i = 0; i < (shop.twoMotors ? 2 : 4); i++) {
            double[] turns = e.motor("-" + MOTORS[i], Kind.MOTORS, TURNED).turns;
            turns[i] = -1;
            if (shop.twoMotors) turns[i + 2] = -1;
        }
        e.motor("held", Kind.HELD, HELD);
        addDead(e.all, e.all.get(0));
        if (wheels == 0) e.sensor();
        else if (wheels == 2) e.twoWheels();
        else if (wheels == 3) e.threeWheels(gyro);
        else if (byEncoders && plain) e.plainDriveWheels();
        else if (byEncoders) e.driveWheels();
        return e.all;
    }

    // ---- Motors ---------------------------------------------------------------------------------------------

    private Explanation motor(String name, Kind kind, double unlikely) {
        Explanation e = new Explanation(shop, kind, name, unlikely);
        all.add(e);
        return e;
    }

    /** With these cables, one of the motors may do nothing. */
    static void addDead(List<Explanation> all, Explanation cables) {
        String which = cables.isUsual() ? "" : cables.name + " ";
        boolean two = cables.shop().twoMotors;
        for (int i = 0; i < (two ? 2 : 4); i++) {
            Explanation e = new Explanation(cables, Kind.DEAD, which + "0" + MOTORS[i], cables.unlikely + DEAD, null, null);
            e.turns[i] = 0;
            if (two) e.turns[i + 2] = 0;
            all.add(e);
        }
    }

    /**
     * The ways to plug in the motors of a robot with plain wheels. Both wheels on a side do the same, so all that counts is which motors
     * are on which side.
     */
    private void sides(boolean[] reversed, boolean byEncoders) {
        cables(reversed, 3, 0, 1, 2, 3);
        for (int left = 0; left < 4 && !shop.twoMotors; left += 2) {
            for (int right = 1; right < 4; right += 2) {
                int[] wheel = {0, 1, 2, 3};
                wheel[left] = right;
                wheel[right] = left;
                cables(reversed, 3, wheel);
            }
        }
        // If all of them have changed sides and now run the other way round, a robot without odometry wheels can't tell: it sees the same if it
        // is only their encoders, and then it drives the other way.
        cables(reversed, byEncoders && (reversed[0] != reversed[1] || reversed[2] != reversed[3]) ? 0 : 3, 1, 0, 3, 2);
    }

    /**
     * The 24 ways to plug in four motors.
     *
     * @param sure with more exchanges than this, the robot can't be sure that it is this one
     */
    private void cables(boolean[] reversed, int sure) {
        for (int a = 0; a < 4; a++) {
            for (int b = 0; b < 4; b++) {
                for (int c = 0; c < 4; c++) {
                    if (a != b && a != c && b != c) cables(reversed, sure, a, b, c, 6 - a - b - c);
                }
            }
        }
    }

    /** @param wheel which wheel each of the four motors turns */
    private void cables(boolean[] reversed, int sure, int... wheel) {
        StringBuilder name = new StringBuilder(); // fl>fr is what turned the front left wheel and now turns the front right one, and so on
        boolean[] told = new boolean[4];
        int exchanges = 0;
        for (int i = 0; i < 4; i++) {
            if (told[i] || wheel[i] == i) continue;
            name.append(exchanges == 0 ? "" : "+").append(MOTORS[i]);
            for (int k = wheel[i]; k != i; k = wheel[k]) {
                name.append('>').append(MOTORS[k]);
                told[k] = true;
                exchanges++;
            }
        }
        if (shop.twoMotors) exchanges /= 2;
        Kind kind = exchanges > sure ? Kind.MIXED_UP : Kind.MOTORS;
        Explanation e = motor(exchanges == 0 ? "right" : name.toString(), kind, EXCHANGED * exchanges);
        for (int i = 0; i < 4; i++) {
            e.wheel[i] = wheel[i];
            // A motor on the other side of the robot has to run the other way round.
            e.turns[i] = reversed[i] == reversed[wheel[i]] ? 1 : -1;
        }
    }

    /**
     * Says which motors have other cables than in Auto Tune, if the robot makes up for that.
     *
     * @param names the names of the four drive motors in the robot's configuration
     * @param then true if that was so in the last program, and nobody knows whether it still is
     */
    static String aboutMotors(Explanation e, String[] names, boolean then) {
        boolean two = e.shop().twoMotors;
        String turns = then ? " turned the " : " turns the ";
        String motors = e.shop().model.plain ? sides(e.wheel, names, two, then) : list(e.wheel, names, turns);
        String encoders = list(e.counts, names, then ? " counted the " : " counts the "), mixedUp = (then ? "were" : "are") + " mixed up: ";
        String what = motors != null ? "The cables of the " + (two ? "two " : "") + "drive motors " + mixedUp + motors
                : encoders != null ? "The encoder cables of the drive motors " + mixedUp + encoders : "";
        for (int i = 0; i < (two ? 2 : 4) && motors == null; i++) {
            if (e.turns[i] >= 0) continue;
            what = "The " + (two ? SIDES[i] : DriveWheelOdometry.NAMES[i]) + " drive motor (\"" + names[i] + "\")" + turns
                    + "other way round than in Auto Tune.";
        }
        return what + (then ? " That was in the last program. The robot still goes by it, but if you have put it right, it will notice."
                : " The robot makes up for that until you put it right.");
    }

    /**
     * The same for plain wheels: which motors turn wheels on the other side of the robot now, or null if none of them does. Which of the two
     * wheels there that is, nobody can know.
     */
    private static String sides(int[] wheel, String[] names, boolean two, boolean then) {
        String[] moved = new String[2]; // those that were on the left and on the right
        int count = 0;
        for (int i = 0; i < (two ? 2 : 4); i++) {
            if (wheel[i] % 2 == i % 2) continue;
            String name = "\"" + names[i] + "\"";
            moved[i % 2] = moved[i % 2] == null ? name : moved[i % 2] + " and " + name;
            count++;
        }
        if (count == 0) return null;
        boolean all = two || count == 4;
        return moved[0] + (then ? " turned " : count == 4 ? " turn " : " turns ") + (all ? "the wheels" : "a wheel") + " on the right side, and "
                + moved[1] + (all ? " those" : " one") + " on the left side.";
    }

    /** Which wheel each of these cables belongs to now, or null if all of them are where they were. */
    private static String list(int[] wheel, String[] names, String does) {
        List<String> others = new ArrayList<>();
        for (int i = 0; i < 4; i++) {
            if (wheel[i] == i) continue;
            String its = DriveWheelOdometry.NAMES[wheel[i]], name = "\"" + names[i] + "\"";
            others.add(name + (others.isEmpty() ? does + its + " wheel" : " the " + its + " one"));
        }
        if (others.isEmpty()) return null;
        StringBuilder list = new StringBuilder(others.get(0));
        for (int i = 1; i < others.size(); i++) list.append(i + 1 < others.size() ? ", " : " and ").append(others.get(i));
        return list.append('.').toString();
    }

    // ---- Encoders of the drive motors -----------------------------------------------------------------------

    /**
     * The encoders have changed places, alone or together with their motors. If more than two motors have done that with both cables, the
     * robot does the same as after one exchange, only turned to another side. Or it does everything right, but turned to another side, and
     * then nobody can notice anything.
     */
    private void driveWheels() {
        for (int k = 1; k < 24; k++) {
            Explanation motors = all.get(k), alone = motor("encoders " + motors.name, motors.kind, motors.unlikely);
            System.arraycopy(motors.wheel, 0, alone.counts, 0, 4);
            if (motors.kind == Kind.MIXED_UP) continue;
            Explanation both = motor("both " + motors.name, Kind.MIXED_UP, motors.unlikely);
            System.arraycopy(motors.wheel, 0, both.wheel, 0, 4);
            System.arraycopy(motors.turns, 0, both.turns, 0, 4);
            System.arraycopy(motors.wheel, 0, both.counts, 0, 4);
        }
        takenFor(all, all.get(0), pods.driveWheels);
    }

    /**
     * The same for plain wheels. Their encoders only tell how far the robot goes ahead. So it only matters that one counts another wheel if
     * that runs the other way round. If two motors have changed sides with both cables, the robot does the same as if it had been the
     * other two, only backward.
     */
    private void plainDriveWheels() {
        List<Explanation> ways = new ArrayList<>(all);
        for (Explanation motors : ways) {
            if (motors.kind != Kind.MOTORS || motors.isUsual()) continue;
            boolean around = false, moved = false;
            for (int i = 0; i < 4; i++) {
                around |= motors.turns[i] < 0;
                moved |= motors.wheel[i] != i;
            }
            if (!around) continue;
            if (moved) System.arraycopy(motors.wheel, 0, motor("encoders " + motors.name, Kind.MOTORS, motors.unlikely).counts, 0, 4);
            Explanation both = motor("both " + motors.name, Kind.MIXED_UP, motors.unlikely + (moved ? 0 : 1));
            System.arraycopy(motors.wheel, 0, both.wheel, 0, 4);
            System.arraycopy(motors.turns, 0, both.turns, 0, 4);
            System.arraycopy(motors.wheel, 0, both.counts, 0, 4);
            if (!moved) System.arraycopy(motors.turns, 0, both.counting, 0, 4);
        }
        takenFor(all, all.get(0), pods.driveWheels);
    }

    /**
     * What the drivers should hear about cables that the robot can't make up for.
     *
     * @param e what fits best, or null if nothing fits
     * @param names the names of the four drive motors in the robot's configuration
     */
    static String aboutWheels(Explanation e, String[] names) {
        String check = " Check that both cables of each drive motor are where they were in the last Auto Tune.";
        if (e == null) return "The drive wheels do not roll the way their motors push them." + check;
        boolean two = e.shop().twoMotors;
        for (int i = 0; i < 4; i++) {
            if (e.counting[i] > 0) continue;
            return "The " + (two ? SIDES[i] : DriveWheelOdometry.NAMES[i]) + " drive motor (\"" + names[i]
                    + "\") and its encoder turn the other way round than in the last Auto Tune. Run \"Lodestar 1: Auto Tune\" again.";
        }
        if (two) return "The two drive motors seem to have each other's cables." + check;
        String[] pair = new String[2]; // the motors that have changed places, and the others
        int moved = 0;
        for (int i = 0; i < 4; i++) {
            boolean stays = e.wheel[i] == i;
            int which = stays ? 1 : 0;
            pair[which] = (pair[which] == null ? "" : pair[which] + " and ") + "\"" + names[i] + "\"";
            if (!stays) moved++;
        }
        // If two motors have changed places with both of their cables, the robot does the same as if it had been the other two.
        boolean either = moved == 2 && Arrays.equals(e.wheel, e.counts);
        return "Some drive motors seem to have each other's cables" + (either ? ", most likely " + pair[0] + ", or " + pair[1] : "") + "." + check;
    }

    /** From now on, the robot takes its encoders for those of the wheels that they count if {@code now} is true. */
    static void takenFor(List<Explanation> all, Explanation now, DriveWheels wheels) {
        for (Explanation one : all) one.takenFor(now, wheels);
    }

    // ---- Odometry -------------------------------------------------------------------------------------------

    private void odometry(String name, Kind kind, double unlikely, String says, double[]... counts) {
        all.add(new Explanation(all.get(0), kind, name, unlikely, new WrongOdometry(model, pods, counts), says));
    }

    private static double[] row(double... numbers) {
        return numbers;
    }

    /**
     * False if nobody can tell what the strafe wheel counts. On a robot with plain wheels it only rolls while the robot turns, and the
     * closer it is to the point that the robot turns around, the less. Such a robot also slides to the side a little then.
     */
    private boolean tellsInTurns() {
        return !model.plain || Math.abs(pods.strafeForward - model.pivotForward) > (model.scrapes ? FAR_IF_IT_SLIDES : FAR);
    }

    private void twoWheels() {
        double same = pods.forwardReversed == pods.strafeReversed ? 1 : -1;
        odometry("swapped", Kind.ODOMETRY, EXCHANGED, "The two odometry wheels have each other's cables. Exchange them.",
                row(0, same), row(same, 0));
        odometry("-forward", Kind.ODOMETRY, BACKWARD, backward("forward"), row(-1, 0), row(0, 1));
        if (tellsInTurns()) odometry("-strafe", Kind.ODOMETRY, BACKWARD, backward("strafe"), row(1, 0), row(0, -1));
        odometry("-both", Kind.ODOMETRY, BACKWARD, "Both odometry wheels count backward. Turn them around" + AGAIN, row(-1, 0), row(0, -1));
        odometry("0forward", Kind.STUCK, STUCK, stuck("forward"), row(0, 0), row(0, 1));
        if (tellsInTurns()) odometry("0strafe", Kind.STUCK, STUCK, stuck("strafe"), row(1, 0), row(0, 0));
        odometry("0both", Kind.STUCK, STUCK, stuck(), row(0, 0), row(0, 0));
    }

    private void sensor() {
        String turned = "The odometry sensor sits another way round than in the last Auto Tune. Turn it back" + AGAIN;
        odometry("turned 180", Kind.ODOMETRY, TURNED, turned, row(-1, 0), row(0, -1));
        odometry("turned 90", Kind.ODOMETRY, TURNED, turned, row(0, 1), row(-1, 0));
        odometry("turned -90", Kind.ODOMETRY, TURNED, turned, row(0, -1), row(1, 0));
        odometry("0both", Kind.STUCK, STUCK, "The odometry sensor does not count how the robot drives. Check that it can see the floor,"
                + " from the right height.", row(0, 0), row(0, 0));
    }

    private void threeWheels(boolean gyro) {
        boolean[] back = {pods.forwardReversed, pods.forwardRightReversed, pods.strafeReversed};
        for (int a = 0; a < 3; a++) {
            for (int b = 0; b < 3; b++) {
                int[] wheel = {a, b, 3 - a - b};
                if (a == b || a == 0 && b == 1) continue;
                double[][] counts = new double[3][3];
                int stays = -1;
                for (int i = 0; i < 3; i++) {
                    counts[i][wheel[i]] = back[i] == back[wheel[i]] ? 1 : -1;
                    if (wheel[i] == i) stays = i;
                }
                String says = stays < 0 ? "The cables of the three odometry wheels are mixed up. Put them back the way they were" + AGAIN
                        : "The " + THREE[stays == 0 ? 1 : 0] + " and the " + THREE[stays == 2 ? 1 : 2]
                        + " odometry wheel have each other's cables. Exchange them.";
                odometry("three " + a + b + wheel[2], Kind.ODOMETRY, stays < 0 ? 2 * EXCHANGED : EXCHANGED, says, counts);
            }
        }
        for (int i = 0; i < 3; i++) {
            String one = THREE[i];
            if (i < 2 || tellsInTurns()) odometry("-" + one, Kind.ODOMETRY, BACKWARD, backward(one), butFor(-1, i));
            // Without the left or the right one, the robot can go on by the gyro, but nothing else can.
            Kind kind = i == 2 ? Kind.STUCK : gyro ? Kind.STUCK_BUT_KNOWN : Kind.ODOMETRY;
            if (i < 2 || tellsInTurns()) odometry("0" + one, kind, STUCK, stuck(one), butFor(0, i));
            for (int k = 0; k < i; k++) odometry("0" + THREE[k] + "+" + one, Kind.STUCK, 2 * STUCK, stuck(THREE[k], one), butFor(0, k, i));
        }
        odometry("-all", Kind.ODOMETRY, BACKWARD, "All three odometry wheels count backward. Turn them around" + AGAIN,
                butFor(-1, 0, 1, 2));
        odometry("0all", Kind.STUCK, STUCK, stuck(), butFor(0, 0, 1, 2));
    }

    /** All three wheels count what they should, but these count so many times as much. */
    private static double[][] butFor(double counts, int... these) {
        double[][] all = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
        for (int i : these) all[i][i] = counts;
        return all;
    }

    private static String backward(String wheel) {
        return "The " + wheel + " odometry wheel counts backward. Turn it around" + AGAIN;
    }

    /** @param which one or two of the odometry wheels, or none if it is all of them */
    private static String stuck(String... which) {
        String what = which.length == 0 ? "odometry wheels" : which.length == 1 ? which[0] + " odometry wheel"
                : which[0] + " and the " + which[1] + " odometry wheel";
        return "The " + what + (which.length == 1
                ? " does not count how the robot drives. Check that nothing blocks it, that it touches the floor, and its cable."
                : " do not count how the robot drives. Check that nothing blocks them, that they touch the floor, and their cables.");
    }
}
