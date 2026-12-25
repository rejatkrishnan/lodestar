package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;

import io.github.rejatkrishnan.lodestar.geometry.Angles;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;
import io.github.rejatkrishnan.lodestar.mechanism.TuningConsole;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import io.github.rejatkrishnan.lodestar.tuning.AutoTuner;
import io.github.rejatkrishnan.lodestar.tuning.TapeQuestion;
import java.lang.reflect.Proxy;

/** Somebody with a tape measure and a gamepad, who tunes a robot that cannot know where it is. */
final class Person {
    final SimHardware h;
    final AutoTuner tuner;
    int asked;

    Person(SimHardware h, LodestarRobot robot) {
        this.h = h;
        robot.connect((RobotHardware) Proxy.newProxyInstance(Person.class.getClassLoader(), new Class<?>[] {RobotHardware.class},
                (proxy, method, args) -> method.getName().equals("isSimulated") ? (Object) false
                        : method.getName().equals("truePose") ? null : method.invoke(h, args)));
        tuner = new AutoTuner(robot);
    }

    /** Goes on until the next question. */
    TapeQuestion next() {
        while (tuner.question() == null && !tuner.step()) h.advance(0.010);
        if (tuner.question() != null) asked++;
        return tuner.question();
    }

    void press(TapeQuestion question, String button) {
        TuningConsole.Keys keys = new TuningConsole.Keys();
        keys.yes = button.equals("A");
        keys.no = button.equals("B");
        keys.up = button.equals("up");
        keys.down = button.equals("down");
        keys.left = button.equals("left");
        keys.right = button.equals("right");
        question.press(keys);
        tuner.step();
        h.advance(0.010);
    }

    /** The number on the Driver Station. */
    double shown(TapeQuestion question) {
        for (String line : question.lines()) if (line.contains(" cm)")) return Double.parseDouble(line.trim().split(" ")[0]);
        throw new AssertionError("no number in " + question.lines());
    }

    void enter(TapeQuestion question, double inches) {
        while (shown(question) < inches - 0.5) press(question, "right");
        while (shown(question) > inches + 0.5) press(question, "left");
        while (shown(question) < inches - 0.051) press(question, "up");
        while (shown(question) > inches + 0.051) press(question, "down");
    }

    /** Turns the robot with the D-pad until it looks as if it faced exactly the way it did then. Returns how often that took a button. */
    int lineUp(TapeQuestion question, Pose then) {
        for (int presses = 0; presses < 40; presses++) {
            double off = Math.toDegrees(Angles.wrap(h.truePose().heading - then.heading));
            if (Math.abs(off) < 0.4) return presses;
            press(question, off > 0 ? "right" : "left");
            wait(0.8);
        }
        throw new AssertionError("The robot cannot be lined up, it is at " + h.truePose());
    }

    void wait(double seconds) {
        for (double end = h.sim.seconds() + seconds; h.sim.seconds() < end; h.advance(0.010)) tuner.step();
    }

    /** Nobody touches a button for a while, and the robot has to stand still. */
    void takesTime(double seconds) {
        Pose stood = h.truePose();
        wait(seconds);
        assertEquals("it moved while somebody was at it", 0, h.truePose().distanceTo(stood), 0.2);
    }
}
