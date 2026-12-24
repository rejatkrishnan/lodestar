package org.firstinspires.ftc.teamcode.race.tuner;

import java.util.LinkedHashMap;
import java.util.Map;

/** Takes the place of Pedro Pathing's class with the same name: a list of tuning steps. */
public abstract class Procedure {
    enum Language {
        JAVA
    }

    /** What was measured, by the names that the tuner uses. */
    public final Map<String, Double> results = new LinkedHashMap<>();

    Procedure(String name, String description) {}

    public abstract void run() throws InterruptedException;

    protected <T> T runOpMode(TuningOpMode<T> step) throws InterruptedException {
        return step.go();
    }

    void abort(String why) {
        throw new IllegalStateException(why);
    }

    Inputs inputs(String name, String description) {
        return new Inputs();
    }

    void awaitInputs(Inputs inputs) {}

    void result(String name, Object value) {
        results.put(name, ((Number) value).doubleValue());
    }

    void code(Language language, String text) {}
}
