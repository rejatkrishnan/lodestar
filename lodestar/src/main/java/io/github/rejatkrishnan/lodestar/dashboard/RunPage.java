package io.github.rejatkrishnan.lodestar.dashboard;

import io.github.rejatkrishnan.lodestar.hardware.Logs;
import io.github.rejatkrishnan.lodestar.season.Game;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/** Answers the page that shows what a robot did during its last runs. */
final class RunPage {
    private RunPage() {}

    /** The names of the runs that were kept, the newest first. Tuning is left out, because it is no run. */
    static List<String> names(Logs logs) {
        List<String> runs = new ArrayList<>();
        if (logs != null) for (String each : logs.names()) if (each.endsWith("-run")) runs.add(each);
        return runs;
    }

    /** The log of one of these runs. */
    static String read(Logs logs, String name) throws Server.Refused {
        String log = names(logs).contains(name) ? logs.read(name) : null;
        if (log == null) throw new Server.Refused("This run is not kept any more.");
        return log;
    }

    /**
     * What happened during a run, and what went wrong. The page reads the numbers from the log by itself, so this only names rows of it.
     *
     * @param game what stands on the field, or null if nobody knows
     */
    static String look(String log, Game game) throws Server.Refused {
        RunReport run;
        try {
            run = new RunReport(new RunTable(log), game);
        } catch (IllegalArgumentException e) {
            throw new Server.Refused(e.getMessage());
        }
        RunTable table = run.table;
        Json j = new Json().open();
        j.key("version").text(table.version).key("opMode").text(table.opMode);
        j.key("length").number(table.length).key("width").number(table.width);
        Dashboard.describeField(j, game);
        j.key("rows").number(table.rows).key("start").number(run.start).key("last").number(run.last);
        j.key("byHand").flag(run.byHand).key("plan").number(run.spans.indexOf(run.plan()));
        j.key("pushes").openList();
        if (run.pushes != null) for (double each : run.pushes) j.number(each);
        j.closeList().key("parts").openList();
        for (RunTable.Part p : table.parts) j.open().key("name").text(p.name).key("kind").text(p.kind).close();
        j.closeList().key("spans").openList();
        for (RunReport.Span s : run.spans) {
            j.open().key("lane").text(s.lane).key("what").text(s.what);
            j.key("from").number(s.from).key("to").number(s.to).key("how").text(s.how).close();
        }
        j.closeList().key("drives").openList();
        for (RunReport.Drive d : run.drives) {
            j.open().key("span").number(run.spans.indexOf(d.command)).key("path").flag(d.path).key("inches").number(d.inches);
            j.key("planned").number(d.planned).key("furthest").number(d.furthest).key("furthestAt").number(d.furthestAt);
            j.key("missed").number(d.missed).key("missedTurn").number(d.missedTurn).close();
        }
        j.closeList().key("rounds").openList();
        for (RunReport.Round r : run.rounds) {
            j.open().key("from").number(r.from).key("setsOut").number(r.setsOut).key("to").number(r.to).key("drives").number(r.drives).close();
        }
        j.closeList().key("launcher").text(run.launches.wheel == null ? "" : run.launches.wheel.name).key("launches").openList();
        for (List<RunLaunches.Ball> set : run.launches.sets) {
            j.openList();
            for (RunLaunches.Ball b : set) {
                j.open().key("row").number(b.row).key("to").number(b.to).key("rpm").number(b.rpm).key("goal").number(b.goal);
                j.key("lost").number(b.lost).key("back").number(b.back).close();
            }
            j.closeList();
        }
        j.closeList().key("findings").openList();
        for (RunCheck.Finding f : run.findings) {
            j.open().key("kind").text(f.kind.name().toLowerCase(Locale.US)).key("what").text(f.what).key("advice").text(f.advice);
            j.key("places").openList();
            for (int[] place : f.places) j.openList().number(place[0]).number(place[1]).closeList();
            j.closeList().close();
        }
        return j.closeList().close().toString();
    }
}
