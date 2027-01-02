package io.github.rejatkrishnan.lodestar.tuning;

import io.github.rejatkrishnan.lodestar.Words;
import io.github.rejatkrishnan.lodestar.mechanism.TuningConsole;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * Something that only a person can say, such as how far the robot has really driven. {@link AutoTuner} asks it, and the robot goes on once
 * there is an answer.
 */
public final class Question {
    /** The first press turns the robot so many degrees. Each time it has to turn the other way, it turns half as far, but no less than that. */
    private static final double TURNS = 4, LEAST = 0.25;

    /** Which way a robot has gone, seen from behind it. */
    enum Way { AHEAD, BACK, LEFT, RIGHT }

    private final String[] text;
    private final String no; // what B means, or null
    private double inches; // the number as it is now, or NaN if there is nothing to measure
    private boolean yes, refused;

    // Only if the robot has to be lined up with the tape
    private boolean linesUp;
    private double degrees, step = TURNS, lastTurn;
    private String wrong; // what was wrong with the last answer, or null

    // Only if somebody has to say which way the robot has gone
    private boolean asksForWay, onlyAside, onlyAlong;
    private Way way;

    private Question(double inches, String no, String... text) {
        this.inches = inches;
        this.no = no;
        this.text = text;
    }

    /**
     * @param known the robot has been measured before, and that can still be right
     * @param only it is the only one of its kind, because the robot can't slide to the side
     */
    static Question putTape(boolean ahead, boolean known, boolean only) {
        return new Question(Double.NaN, known ? "keep what was measured last time" : null,
                measure(ahead, only), "",
                "Put a strip of tape on the floor, along the " + edge(ahead) + " of the robot.",
                "Then step back and press A. The robot " + (ahead ? "drives 3 feet ahead" : "slides 3 feet to its left")
                        + ", slowly.");
    }

    /** @param inches about how far the robot thinks it was */
    static Question howFar(boolean ahead, double inches, boolean only) {
        return new Question(Math.rint(10 * inches) / 10, "it did not " + (ahead ? "drive ahead" : "slide to its left"),
                measure(ahead, only), "",
                "How far is it now from the tape to the " + edge(ahead) + " of the robot?");
    }

    private static String measure(boolean ahead, boolean only) {
        return only ? "MEASURE THIS" : "MEASURE " + (ahead ? 1 : 2) + " OF 2";
    }

    /** The same for an OTOS, which only has to know how far it went ahead. */
    static Question putTapeForOtos(boolean known) {
        return new Question(Double.NaN, known ? "keep what was measured last time" : null,
                "MEASURE 1 OF 2", "",
                "Put a strip of tape on the floor, exactly along the BACK edge of the robot. Leave it there until the end.",
                "Then step back and press A. The robot drives 3 feet ahead, slowly.");
    }

    /** After that it comes back to the tape and turns around a few times. */
    static Question howFarForOtos(double inches) {
        return new Question(Math.rint(10 * inches) / 10, "it did not drive ahead",
                "MEASURE 1 OF 2", "",
                "How far is it now from the tape to the BACK edge of the robot?",
                "Then step back. After A it drives back and turns around " + AutoTuner.TURNS + " times next to the tape.");
    }

    /** Its gyro has counted these turns, but it may count a little too much or too little. */
    static Question lineUp() {
        Question question = new Question(Double.NaN, null,
                "MEASURE 2 OF 2", "",
                "Turn the robot with the D-pad until its BACK edge is exactly in line with the tape again.",
                "It does not matter if there is a gap between them.");
        question.linesUp = true;
        return question;
    }

    /** The names of the motors don't fit, and without odometry that anybody can trust, the robot can't know where its front is. */
    static Question whichWay(boolean ahead) {
        Question question = ahead
                ? new Question(Double.NaN, null, "WHICH WAY DID IT GO?  1 OF 2", "",
                        "The four motor names in " + Words.robot() + " are in another order than the wheels. The robot sorts that out by itself,"
                                + " but it has to know where its front is.",
                        "Stand behind the robot and look the same way as its front. Which way has it just gone?", "",
                        "D-pad up: AHEAD, its front first", "D-pad down: BACK, its back first", "D-pad left or right: to that side")
                : new Question(Double.NaN, null, "WHICH WAY DID IT GO?  2 OF 2", "",
                        "Stand behind the robot again. Which way has it gone now?", "",
                        "D-pad left: to its LEFT", "D-pad right: to its RIGHT");
        question.asksForWay = true;
        question.onlyAside = !ahead;
        return question;
    }

    /** Plain wheels drive ahead and back alike, so this is how the robot gets to know which end is its front. */
    static Question frontOrBack() {
        Question question = new Question(Double.NaN, null, "WHICH WAY DID IT GO?", "",
                "Stand behind the robot and look the same way as its front. Which way has it just gone?", "",
                "D-pad up: AHEAD, its front first", "D-pad down: BACK, its back first");
        question.asksForWay = question.onlyAlong = true;
        return question;
    }

    /**
     * Such a robot can't show either which way its side-to-side odometry wheel counts. But it knows that, once it knows where that one is.
     *
     * @param inches how far the wheel is from the point that the robot turns around
     */
    static Question whereIsTheWheel(double inches) {
        Question question = new Question(Double.NaN, null, "WHERE IS THE SIDE-TO-SIDE WHEEL?", "",
                String.format(Locale.US, "The robot has just turned around on the spot. Its side-to-side odometry wheel, the one that rolls when you push"
                        + " the robot to the side, is %.1f in away from the middle of that turn. On which side of it is the wheel?", inches), "",
                "D-pad up: closer to the FRONT of the robot", "D-pad down: closer to the BACK of the robot");
        question.asksForWay = question.onlyAlong = true;
        return question;
    }

    /** The same if the wheel is so close to there that nobody can see it. */
    static Question slideIt(boolean again) {
        return new Question(Double.NaN, null, "SLIDE THE ROBOT", "",
                "Slide the robot about 4 inches to its LEFT, without turning it. Its motors are off now.", "Then step back and press A.",
                again ? "It has to go further than the last time." : "");
    }

    private static String edge(boolean ahead) {
        return ahead ? "BACK edge" : "RIGHT side";
    }

    /** What to show on the Driver Station. */
    public List<String> lines() {
        List<String> all = new ArrayList<>(Arrays.asList(text));
        if (asksForWay) return all;
        all.add("");
        if (!Double.isNaN(inches)) {
            all.add(String.format(Locale.US, "    %.1f in  (%.1f cm)", inches, 2.54 * inches));
            all.add("");
            all.add("D-pad up and down: 0.1 in    right and left: 1 in");
            all.add("A: that is right");
        }
        if (linesUp) {
            all.add("D-pad left and right: turn it. Each change of direction makes the steps smaller.");
            all.add("A: it is exactly in line. Step back first, because it goes on by itself then.");
            if (wrong != null) all.add(wrong);
        }
        if (no != null) all.add("B: " + no);
        return all;
    }

    /** Takes in which buttons have been pressed. */
    public void press(TuningConsole.Keys keys) {
        if (asksForWay) {
            if (keys.left != keys.right && !onlyAlong) way = keys.left ? Way.LEFT : Way.RIGHT;
            else if (keys.up != keys.down && !onlyAside) way = keys.up ? Way.AHEAD : Way.BACK;
            return;
        }
        if (keys.yes) yes = true;
        else if (keys.no && no != null) refused = true;
        if (linesUp && keys.left != keys.right) {
            double turn = keys.left ? 1 : -1;
            if (turn * lastTurn < 0) step = Math.max(LEAST, step / 2);
            lastTurn = turn;
            degrees += turn * step;
        }
        if (Double.isNaN(inches)) return;
        inches += (keys.up ? 0.1 : 0) - (keys.down ? 0.1 : 0) + (keys.right ? 1 : 0) - (keys.left ? 1 : 0);
        inches = Math.max(0, inches);
    }

    /** True while the robot has to go where the buttons send it. */
    boolean linesUp() {
        return linesUp;
    }

    /** How far the buttons have turned the robot to the left by now, in degrees. */
    double degrees() {
        return degrees;
    }

    /** That answer cannot be right, so it asks again. */
    void askAgain(String why) {
        wrong = why;
        yes = false;
    }

    /** The simulator knows how far it was. */
    void answer(double measured) {
        inches = measured;
        yes = true;
    }

    /** The simulator knows which way it went. */
    void answer(Way really) {
        way = really;
    }

    /** Which way the robot has gone. */
    Way way() {
        return way;
    }

    boolean isAnswered() {
        return yes || refused || way != null;
    }

    /** True if B was pressed. */
    boolean isRefused() {
        return refused;
    }

    double inches() {
        return inches;
    }
}
