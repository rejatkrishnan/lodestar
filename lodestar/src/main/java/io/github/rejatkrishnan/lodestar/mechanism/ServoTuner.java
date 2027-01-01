package io.github.rejatkrishnan.lodestar.mechanism;

import java.util.Locale;
import java.util.Map;

/**
 * Tunes a mechanism with servos that go to a place by themselves. A person moves it with the stick to places that are easy to see. From that it knows
 * which position each servo needs for any other place. And because no servo says when it has arrived, the person does that once for each direction.
 */
final class ServoTuner {
    /** The stick moves a servo by so much of its range in a second, and while two of them are compared, by so much. */
    private static final double BY_STICK = 0.3, FINELY = 0.05;

    /** Seconds that each of two servos holds it while they are compared. */
    private static final double TURN = 0.8;

    /** Seconds until a person has noticed that something has stopped, and pressed a button. */
    private static final double NOTICES = 0.2;

    /** It goes with this part of the speed that it has shown. Then it can keep up, also with a weaker battery and a warm servo. */
    private static final double PART = 0.8;

    private final PositionMotor m;
    private final ServoPlaces servos;
    private final TuningConsole c;
    private final String title;
    private final int steps;
    private int step;
    private final double[] marks = new double[2], places = new double[2]; // positions of the first servo, and where the mechanism was there
    private double low, high, start;
    private double place, seconds; // where it is now, and when

    ServoTuner(PositionMotor motor, ServoPlaces itsServos, TuningConsole console) {
        m = motor;
        servos = itsServos;
        c = console;
        title = motor.name().toUpperCase(Locale.US);
        steps = 4 * servos.count() - 2 + (isLift() ? 1 : 3);
    }

    private boolean isLift() {
        return m.shape().equals("lift");
    }

    Map<String, Double> run() {
        m.beginTuning();
        try {
            c.waitForYes(title, "", "As soon as you go on, its servo turns to the middle of its range, and it does that quickly.",
                    "Keep hands and wires clear.", "",
                    "Does it turn on and on instead? Then press STOP. It is a continuous servo, and that needs an encoder.", "", "A: go");
            for (int i = 0; i < servos.count(); i++) learn(i);
            findEnds();
            measureSpeed();
            watch();
            return m.measured();
        } finally {
            m.endTuning();
        }
    }

    /** Two places say which position this servo needs for any other one. */
    private void learn(int servo) {
        double[] its = new double[2];
        for (int i = 0; i < 2; i++) {
            step++;
            if (servo == 0) {
                its[i] = marks[i] = findPlace(i, i == 0 ? 0.5 : marks[0]);
            } else {
                servos.only(0, marks[i]);
                c.waitForYes(title(), "", "Look where it is now. The next servo has to bring it to the same place.", "", "A: I know where it is");
                double rough = move(servo, i == 0 ? 1 - marks[0] : its[0], "Now only \"" + servos.name(servo) + "\" moves it.",
                        "Bring it back to the same place.");
                step++;
                its[i] = compare(servo, marks[i], rough);
            }
        }
        if (Math.abs(its[1] - its[0]) < 0.02) {
            throw new TuningConsole.Problem("\"" + servos.name(servo) + "\" hardly had to turn between those two places. Check that its cable is plugged"
                    + " in, and that it really turns the mechanism.");
        }
        servos.goes(servo, its[0], places[0], its[1], places[1]);
    }

    private String title() {
        return String.format(Locale.US, "%s, part 1: show it (%d of %d)", title, step, steps);
    }

    /** One of the first two places. The person says how far it is up to there if that is not clear. */
    private double findPlace(int which, double from) {
        if (isLift()) {
            double position = move(0, from, which == 0 ? "Move it to the lowest place it goes." : "Move it to the highest place it should ever go.");
            if (which == 1) places[1] = c.distance(m.highest() - m.lowest());
            return position;
        }
        boolean arm = m.shape().equals("arm");
        String usual = which == 0 ? arm ? "Hold it level with the floor, reaching outward." : "Point it straight ahead."
                : arm ? "Point it straight up." : "Turn it a quarter turn to the left.";
        places[which] = 90 * which;
        double position = move(0, from, usual, "B: it can't get there");
        if (!Double.isNaN(position)) return position;
        position = move(0, last, TuningConsole.ANYWHERE);
        places[which] = c.angle(arm);
        if (which == 1 && Math.abs(places[1] - places[0]) < 10) throw new TuningConsole.Problem(TuningConsole.TOO_CLOSE);
        return position;
    }

    private double last; // the position that a servo was moved to last

    /**
     * Lets the person move a servo while the others are limp.
     *
     * @param doing what to do. If the last line begins with "B:", that button is there, too
     * @return its position when A was pressed, or NaN for B
     */
    private double move(int servo, double from, String... doing) {
        boolean mayDoWithout = doing[doing.length - 1].startsWith("B:");
        last = from;
        seconds = c.seconds();
        while (true) {
            servos.only(servo, last);
            TuningConsole.Keys k = c.loop(title(), "", doing[0], mayDoWithout ? "" : doing[doing.length - 1].equals(doing[0]) ? "" : doing[1], "",
                    "Move it with the left stick. A small push moves it slowly.", "A: it is there now", mayDoWithout ? doing[1] : "",
                    String.format(Locale.US, "Servo: %.3f", last));
            last = pushed(last, k.stick, BY_STICK, 0, 1);
            if (k.yes) return last;
            if (k.no && mayDoWithout) return Double.NaN;
        }
    }

    /** Where the stick moves it in this loop. */
    private double pushed(double from, double stick, double fastest, double lowest, double highest) {
        double now = c.seconds(), dt = Math.min(0.1, now - seconds);
        seconds = now;
        return Math.max(lowest, Math.min(highest, from + stick * Math.abs(stick) * fastest * dt));
    }

    /**
     * Two servos that hold the same thing at slightly different places push against each other all the time. So here they take turns, and the person
     * moves one of them until nothing moves any more when they change.
     */
    private double compare(int servo, double first, double from) {
        double position = from, began = seconds = c.seconds();
        while (true) {
            boolean isIts = (int) ((c.seconds() - began) / TURN) % 2 == 1;
            servos.only(isIts ? servo : 0, isIts ? position : first);
            TuningConsole.Keys k = c.loop(title(), "", "Now \"" + servos.name(0) + "\" and \"" + servos.name(servo) + "\" take turns.",
                    "Push the left stick gently until it no longer moves when they change.", "", "A: it stays still",
                    String.format(Locale.US, "Servo: %.3f", position));
            position = pushed(position, k.stick, FINELY, 0, 1);
            if (k.yes) return position;
        }
    }

    /** Now all of its servos hold it, and it knows where it is. */
    private double moveAll(String doing) {
        step++;
        seconds = c.seconds();
        while (true) {
            servos.bringTo(place);
            TuningConsole.Keys k = c.loop(title(), "", doing, "", "Move it with the left stick. A small push moves it slowly.", "A: it is there now",
                    String.format(Locale.US, isLift() ? "Place: %.1f in" : "Place: %.1f degrees", place));
            place = pushed(place, k.stick, BY_STICK * servos.range(), servos.lowest(), servos.highest());
            if (k.yes) return place;
        }
    }

    private void findEnds() {
        place = places[1];
        if (isLift()) {
            low = 0;
            high = places[1];
        } else {
            boolean arm = m.shape().equals("arm");
            double one = moveAll(arm ? "Move it to the lowest place it should ever go." : "Turn it as far right as it should ever go.");
            double two = moveAll(arm ? "Move it to the highest place it should ever go." : "Turn it as far left as it should ever go.");
            low = Math.min(one, two);
            high = Math.max(one, two);
            if (high - low < 5) throw new TuningConsole.Problem("Those two ends are too close together. Try again.");
        }
        start = moveAll("Put it where it will be when you press INIT before a match.");
    }

    private void measureSpeed() {
        String part = title + ", part 2: how fast it is";
        seconds = c.seconds();
        while (place != low) { // gently
            place += Math.copySign(Math.min(Math.abs(low - place), BY_STICK * servos.range() * (c.seconds() - seconds)), low - place);
            seconds = c.seconds();
            servos.bringTo(place);
            c.loop(part, "", "It goes to its " + (isLift() ? "lowest place" : "first end") + ".");
        }
        double longest = 0;
        for (double to : new double[] {high, low}) {
            c.waitForYes(part, "", "Now it goes to its other end, as fast as it can.", "Press A again in the moment when it stops there.", "", "A: go");
            double began = c.seconds();
            servos.bringTo(place = to);
            c.waitForYes(part, "", "Press A in the moment when it stops.", "", "A: it has stopped");
            longest = Math.max(longest, c.seconds() - began - NOTICES);
        }
        double fastest = PART * Math.min(3 * servos.range(), (high - low) / Math.max(0.05, longest));
        m.useServos(low, high, start, place);
        m.useLimits(fastest, PositionMotor.SETS_OFF * fastest);
    }

    /** It moves as it will in a match, until somebody likes it. */
    private void watch() {
        boolean up = true;
        double since = c.seconds();
        m.testVolts(Double.NaN);
        while (true) {
            m.aim(low + (up ? 0.85 : 0.15) * (high - low));
            TuningConsole.Keys k = c.loop(title + ": does it move well?", "", "This is how it will move.", String.format(Locale.US,
                    "Range: %.1f to %.1f. Top speed: %.0f per second", low, high, m.topSpeed()), "", "A: yes, save it",
                    "B: slower, because it swings or doesn't keep up");
            if (k.yes) return;
            if (k.no) m.useLimits(0.8 * m.topSpeed(), 0.8 * m.acceleration());
            if (!m.atGoal()) since = c.seconds();
            if (c.seconds() - since < 0.6) continue;
            up = !up;
            since = c.seconds();
        }
    }
}
