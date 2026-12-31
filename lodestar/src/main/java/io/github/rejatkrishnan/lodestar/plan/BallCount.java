package io.github.rejatkrishnan.lodestar.plan;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;

/**
 * Knows which balls are in the robot. A camera loses sight of them right in front of it, so some get in that it has never seen, and others that it
 * has seen don't get in. Sensors in the robot know that better, if there are any.
 */
final class BallCount {
    /**
     * A ball lies in front of a sensor for good once that has seen it for so many seconds. Others pass it on their way. So the further that is away
     * from what has been counted until then, the longer it takes: so many seconds for each ball.
     */
    private static final double STAYS = 0.12;

    /** It takes a ball up to so many seconds to get from the front of the robot to its place. */
    private static final double ARRIVES = 1;

    /**
     * The intake needs a moment to stop, and to turn around. After so many seconds, it has two thirds of its new speed. Below this share of its full
     * speed, it stands still, as far as the balls are concerned.
     */
    private static final double SLOWS = 0.06, STILL = 0.05;

    /** Between two balls that pass a sensor, that sees nothing for so many seconds. */
    private static final double APART = 0.03;

    /** If a camera has counted so many balls since a sensor has seen one, that sensor doesn't count. After so many, the drivers hear about it. */
    private static final int MISSED = 3, TOLD = 6;

    /**
     * It doesn't count either if it has gone on seeing something although the robot has launched all of its balls so many times. Two launches are
     * at least so many seconds apart.
     */
    private static final int STUCK = 2;
    private static final double NEXT_LAUNCH = 5;

    /** What the drivers hear, after the name of the sensor. */
    private static final String NEVER = " has not seen the last balls that got in. Check its cable, and where it sits. The robot does not count with"
            + " it until it sees one.";
    private static final String ALWAYS = " sees something all the time. Does a ball hang there, or has a hit moved the sensor? The robot does not"
            + " count with it until that changes.";

    /** After the intake has stopped, balls may still move for so many seconds. */
    private static final double GOES_ON = 1.5;

    /** One that has got out at the intake lies in front of the robot, so a camera sees it within so many seconds. */
    private static final double SEEN_AGAIN = 3;

    /** One of the sensors. */
    private static final class Eye {
        final Traffic.BallSensor sensor;
        final int place; // the number of the ball that covers it, or 0 if each ball passes it
        boolean covered;
        double since = Double.NaN; // when that has changed the last time
        boolean goesOut; // the ball in front of it, going by which way the intake turned when that came. It has been counted like that
        boolean hasSeen; // a ball that has passed it. Before that, nobody knows whether it is plugged in
        double sawAt = Double.NEGATIVE_INFINITY; // something was there then
        int missed; // so many balls since then, going by the camera
        boolean mustSee; // one of these at least. In some robots, the first balls don't pass the place of the last one
        int stuck; // so many launches since it has seen nothing the last time
        double stuckAt = Double.NEGATIVE_INFINITY; // the last one of these
        String told; // what the drivers have heard about it, or null

        Eye(Traffic.BallSensor sensor, int place) {
            this.sensor = sensor;
            this.place = place;
        }

        void sawOne() {
            missed = 0;
            mustSee = false;
        }

        boolean works() {
            return missed < MISSED && stuck < STUCK;
        }

        /** Says what is wrong with it, as soon as that changes. */
        void tells() {
            String wrong = (missed < TOLD || !mustSee) && stuck < STUCK ? null : covered ? ALWAYS : NEVER;
            if (wrong == told) return;
            told = wrong;
            sensor.seems(wrong);
        }
    }

    private final Supplier<SeenBall> unseen;
    private final List<SeenBall> inside = new ArrayList<>();
    private final List<SeenBall> comes = new ArrayList<>(); // a camera says that these have got in within the last second
    private final List<SeenBall> missed = new ArrayList<>(); // it said so of these, too, but no sensor has seen them on their way
    private final List<Eye> eyes = new ArrayList<>();
    private final List<Double> gotOut = new ArrayList<>(); // when each of those got out at the intake that no camera has seen since then
    private double turns; // how fast the intake turns, as far as anybody can tell: 1 is full speed, and less than 0 is the other way
    private double now, moved = Double.NEGATIVE_INFINITY, last = Double.NEGATIVE_INFINITY; // when the intake ran, and when the last one got in
    private int least, most = Integer.MAX_VALUE; // going by the sensors that see the places of single balls

    /** @param unseen makes a ball that no camera has seen */
    BallCount(Supplier<SeenBall> unseen) {
        this.unseen = unseen;
    }

    /** @param place the number of the ball that covers this sensor, or 0 if each ball passes it */
    void add(Traffic.BallSensor sensor, int place) {
        eyes.add(new Eye(sensor, place));
    }

    /** Whether each ball passes a sensor that works. Then a camera doesn't have to count them. */
    private boolean passes() {
        for (int i = 0; i < eyes.size(); i++) if (eyes.get(i).place == 0 && eyes.get(i).hasSeen && eyes.get(i).works()) return true;
        return false;
    }

    /** Whether the robot has any sensors that count. */
    boolean hasSensors() {
        return !eyes.isEmpty();
    }

    /** The camera says that this one is in the robot now. */
    void gotIn(SeenBall ball) {
        if (!eyes.isEmpty()) comes.add(ball);
        if (!passes()) add(ball);
    }

    private void add(SeenBall ball) {
        if (!inside.contains(ball)) inside.add(ball);
        last = now;
    }

    boolean contains(SeenBall ball) {
        return inside.contains(ball) || comes.contains(ball);
    }

    /**
     * Those that may lie on the floor after all, if a camera sees a ball there again. The last one comes last. Those that have passed a sensor are
     * in the robot for sure, so what the camera sees there is another one.
     */
    List<SeenBall> mayBeOut() {
        return new ArrayList<>(passes() ? comes : inside);
    }

    /** A camera sees a ball in front of the robot that wasn't there before. Whether that is one that got out there and doesn't count any more. */
    boolean isKnownToBeOut() {
        while (!gotOut.isEmpty() && now - gotOut.get(0) > SEEN_AGAIN) gotOut.remove(0);
        if (gotOut.isEmpty()) return false;
        gotOut.remove(0);
        return true;
    }

    /** The camera sees this one again, one of {@link #mayBeOut}, so it isn't in the robot. */
    void isOut(SeenBall ball) {
        comes.remove(ball);
        inside.remove(ball);
    }

    /**
     * Takes in what the sensors see.
     *
     * @param takes whether the intake runs, and {@code backward} whether it turns the other way
     */
    void look(double time, boolean takes, boolean backward) {
        double before = now;
        now = time;
        if (eyes.isEmpty()) return; // only a camera counts them
        turns += ((takes ? 1 : backward ? -1 : 0) - turns) * (1 - Math.exp((before - time) / SLOWS));
        if (takes || backward) moved = time;
        for (int i = 0; i < eyes.size(); i++) look(eyes.get(i));
        while (!comes.isEmpty() && time - comes.get(0).gotIn > ARRIVES) isMissed(comes.remove(0));
        for (int i = 0; i < eyes.size(); i++) eyes.get(i).tells();
        places(backward);
        while (inside.size() < least) add(unseen.get());
        while (inside.size() > most && (backward || time - last > ARRIVES)) inside.remove(inside.size() - 1); // it hasn't got there
    }

    private void look(Eye eye) {
        boolean sees = eye.sensor.sees(now - moved <= GOES_ON), backward = turns < -STILL;
        if (!sees) eye.stuck = 0;
        else if (eye.place > 0 || !(now - eye.since > ARRIVES && eye.covered)) { // one that hangs there hides those that come after it
            eye.sawAt = now;
            if (eye.place > 0) eye.sawOne();
        }
        if (!Double.isNaN(eye.since) && sees == eye.covered) return;
        // One comes, or the intake has turned around while it was right there, and it goes back where it came from.
        boolean one = sees ? now - eye.since >= APART : eye.covered && (eye.goesOut ? turns > STILL : backward);
        if (one && eye.place == 0) {
            boolean passed = passes();
            if (!eye.hasSeen && eye.missed < MISSED) inside.removeAll(missed); // so it works, and these never got in
            missed.clear();
            eye.sawOne();
            eye.hasSeen = true;
            onePasses(backward);
            if (!passed) inside.removeAll(comes); // these will pass it in a moment, or they never get in
            eye.goesOut = backward;
        }
        eye.covered = sees;
        eye.since = now;
    }

    private void onePasses(boolean backward) {
        if (!backward) add(comes.isEmpty() ? unseen.get() : comes.remove(0));
        else lastGetsOut();
    }

    private void lastGetsOut() {
        if (inside.isEmpty()) return;
        inside.remove(inside.size() - 1);
        gotOut.add(now);
    }

    /** The camera has counted this one, and it should have arrived by now. */
    private void isMissed(SeenBall ball) {
        boolean passed = passes(), unseen = false;
        for (int i = 0; i < eyes.size(); i++) {
            Eye e = eyes.get(i);
            if (e.sawAt >= ball.gotIn) continue;
            e.missed++;
            e.mustSee |= e.place <= inside.size();
            unseen |= e.place == 0;
        }
        if (unseen) missed.add(ball);
        if (!passed || passes()) return;
        // The sensor has not seen one of them, so its cable is off. Then all of them count.
        for (int i = 0; i < missed.size(); i++) add(missed.get(i));
        for (int i = 0; i < comes.size(); i++) add(comes.get(i));
    }

    /**
     * How many balls there are at least and at most, going by the sensors that see the places of single balls. The balls lie one behind the other,
     * the first one at place 1. So below the last ball that a sensor sees, there is one at each place, unless a sensor says that there is none.
     *
     * @param backward the intake pulls them out again, so one that has left its place is on its way out
     */
    private void places(boolean backward) {
        int top = 0, next = Integer.MAX_VALUE;
        for (int i = 0; i < eyes.size(); i++) {
            Eye e = eyes.get(i);
            if (e.place > top && e.works() && e.covered && now - e.since >= STAYS * Math.max(1, e.place - inside.size())) top = e.place;
        }
        least = top;
        for (int i = 0; i < eyes.size(); i++) {
            Eye e = eyes.get(i);
            if (e.place == 0 || !e.works() || e.covered || !backward && now - e.since < STAYS) continue;
            if (e.place < top) least--;
            else if (e.place > top) next = Math.min(next, e.place);
        }
        most = next == Integer.MAX_VALUE ? next : least + next - 1 - top;
    }

    /** All that are in the robot, as far as anybody can tell. */
    List<SeenBall> all() {
        return new ArrayList<>(inside);
    }

    int size() {
        return inside.size();
    }

    /** How many there are if the sensors can tell, or -1. */
    int surely() {
        return passes() || placesKnow() ? inside.size() : -1;
    }

    /** Whether the sensors at the places of single balls know how many there are. If the last one sees a ball, there are at least so many. */
    boolean placesKnow() {
        return least == most || least > 0 && most == Integer.MAX_VALUE;
    }

    /** Whether a ball is just passing a sensor, or a sensor will tell in a moment if the last one has arrived. */
    boolean waits() {
        for (int i = 0; i < eyes.size(); i++) {
            Eye e = eyes.get(i);
            if (!e.works()) continue;
            if (e.place == 0 && e.covered && now - e.since < ARRIVES) return true;
            if (e.place > 0 && e.place <= inside.size() && now - last <= ARRIVES && !(e.covered && now - e.since >= STAYS)) return true;
        }
        return false;
    }

    /** Somebody knows how many there are. The sensors at the places of single balls know it better. */
    void has(int howMany) {
        if (placesKnow()) return;
        while (inside.size() < howMany) inside.add(unseen.get());
        while (inside.size() > howMany) inside.remove(inside.size() - 1);
    }

    void emptied() {
        inside.clear();
        comes.clear();
        missed.clear();
        for (int i = 0; i < eyes.size(); i++) {
            Eye e = eyes.get(i);
            if (!e.covered || now - e.stuckAt < NEXT_LAUNCH) continue;
            e.stuck++;
            e.stuckAt = now;
        }
    }

    /** So many of them have left it. The first one in is the first one out. */
    void launched(int howMany) {
        for (int i = 0; i < howMany && !inside.isEmpty(); i++) inside.remove(0);
    }

    /** The same, but its intake has turned backward. The last one in is the first one out. A sensor that they pass knows that by itself. */
    void spatOut(int howMany) {
        for (int i = 0; i < howMany && !passes(); i++) lastGetsOut();
    }
}
