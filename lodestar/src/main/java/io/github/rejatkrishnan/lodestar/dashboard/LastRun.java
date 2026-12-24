package io.github.rejatkrishnan.lodestar.dashboard;

import io.github.rejatkrishnan.lodestar.season.Game;

/** Remembers what went wrong in the last run, because the Driver Station says it at the next INIT. */
public final class LastRun {
    private static volatile String opMode = "", trouble;

    private LastRun() {}

    /**
     * Looks for trouble in a run that has just ended. A robot needs a moment for that, so it has a thread of its own there.
     *
     * @param log the table of the run
     * @param game what stands on the field, or null if nobody knows
     */
    public static void look(String log, Game game) {
        RunReport run = new RunReport(new RunTable(log), game);
        if (run.start == run.last) return; // it was never started, so what is known about the one before it still counts
        RunCheck.Finding worst = null;
        int others = 0;
        for (RunCheck.Finding each : run.findings) {
            if (each.kind == RunCheck.Kind.NOTE) continue;
            if (worst == null) worst = each;
            else others++;
        }
        opMode = run.table.opMode;
        trouble = worst == null ? null : (worst.what + ". " + worst.advice + (others == 0 ? "" : others == 1
                ? " One more thing went wrong." : " " + others + " more things went wrong.")).replaceAll("[`*]", "");
    }

    /** The most serious thing that went wrong, and what to do about it. Null if nothing did. */
    public static String trouble() {
        return trouble;
    }

    /** The program that ran. */
    public static String opMode() {
        return opMode;
    }
}
