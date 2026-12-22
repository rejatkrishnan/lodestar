package com.pedropathing.tuning.autotune;

import java.util.LinkedHashMap;
import java.util.Map;

/** Stand-in for Pedro Pathing's class: a list of tuning steps. Every input keeps its default. */
public abstract class Procedure {
    public enum Language {
        JAVA
    }

    public final Map<String, Double> results = new LinkedHashMap<>();

    protected Procedure(String name, String description) {}

    public abstract void run() throws InterruptedException;

    protected <T> T runOpMode(TuningOpMode<T> opMode) throws InterruptedException {
        return opMode.go();
    }

    protected void abort(String why) {
        throw new IllegalStateException(why);
    }

    protected Inputs inputs(String name, String description) {
        return new Inputs();
    }

    protected void awaitInputs(Inputs inputs) {}

    protected void result(String name, Object value) {
        results.put(name, ((Number) value).doubleValue());
    }

    protected void code(Language language, String text) {}
}
