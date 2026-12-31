package io.github.rejatkrishnan.lodestar.dashboard;

import io.github.rejatkrishnan.lodestar.season.Game;
import java.util.Locale;

/** Remembers what went wrong in the last run, and how long its rounds took, because the Driver Station says that at the next INIT. */
public final class LastRun {
    private static volatile String opMode = "", trouble, rounds;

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
        rounds = inWords(run);
    }

    /** One round says little, and most runs have none. */
    private static String inWords(RunReport run) {
        int n = run.rounds.size();
        if (n < 2) return null;
        double all = 0, drives = 0, launches = 0, best = Double.MAX_VALUE;
        for (RunReport.Round r : run.rounds) {
            double took = run.time(r.to) - run.time(r.from);
            all += took;
            best = Math.min(best, took);
            drives += r.drives;
            launches += run.time(r.to) - run.time(r.setsOut) - r.drives;
        }
        return String.format(Locale.US, "%d rounds, %.1f s each: %.1f picking up balls, %.1f driving to the launch place and %.1f launching. "
                + "The best one took %.1f s.", n, all / n, (all - drives - launches) / n, drives / n, launches / n, best);
    }

    /** The most serious thing that went wrong, and what to do about it. Null if nothing did. */
    public static String trouble() {
        return trouble;
    }

    /** How many rounds of driver control there were, and what their time went into. Null if there were fewer than two. */
    public static String rounds() {
        return rounds;
    }

    /** The program that ran. */
    public static String opMode() {
        return opMode;
    }
}
