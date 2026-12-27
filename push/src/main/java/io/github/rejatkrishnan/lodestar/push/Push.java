package io.github.rejatkrishnan.lodestar.push;

import java.io.File;
import java.io.IOException;
import java.util.function.Consumer;
import org.gradle.api.GradleException;

/** One push. Only the team's code goes on the robot if it fits into the app that is there, and the whole app otherwise. */
final class Push {
    // What the robot answers, see PushedCode in the library
    private static final int IN = 1, LATER = 2, NEEDS_THE_APP = 3;

    /** After an installation, the app needs a while until it is back, in seconds. */
    private static final long BACK_WITHIN = 90;

    private final Adb adb;
    private final Consumer<String> says;

    /** @param says shows a line of text to the person at the laptop */
    Push(Adb adb, Consumer<String> says) {
        this.adb = adb;
        this.says = says;
    }

    /** The file for the robot, once somebody needs it. */
    interface Code {
        byte[] file() throws IOException;
    }

    /**
     * @param parts stands for everything in the whole app that a push doesn't exchange
     * @param app the whole app
     */
    void push(String parts, Code code, File app) throws IOException {
        adb.findRobot();
        String its = adb.parts();
        if (its == null && adb.canTakePushes() && !adb.isRunning()) {
            says.accept("The robot's app is not running, so I start it.");
            adb.startApp();
            its = partsOnceItIsBack();
        }
        if (its == null) {
            install(app, "The app on the robot does not know this way of pushing yet.");
        } else if (!its.equals(parts)) {
            install(app, "The app on the robot has other libraries, settings or sensor drivers than your project.");
        } else {
            Adb.Answer answer = adb.send(code.file());
            if (answer.code == IN || answer.code == LATER) says.accept(answer.text);
            else if (answer.code == NEEDS_THE_APP) install(app, answer.text);
            else throw new GradleException(answer.text.isEmpty() ? "The robot has answered something unknown: " + answer.code : answer.text);
        }
    }

    private void install(File app, String why) {
        says.accept(why + " So the whole app goes on the robot now, which takes longer. The next push is quick again.");
        adb.install(app);
        adb.startApp();
        says.accept(partsOnceItIsBack() != null ? "The app is on the robot, with your code."
                : "The app is on the robot, but it does not answer. Quick pushes need Lodestar 0.29.0 or newer in your project.");
    }

    private String partsOnceItIsBack() {
        for (long end = System.nanoTime() + BACK_WITHIN * 1000000000L; System.nanoTime() < end; ) {
            String parts = adb.parts();
            if (parts != null) return parts;
            try {
                Thread.sleep(300);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                return null;
            }
        }
        return null;
    }
}
