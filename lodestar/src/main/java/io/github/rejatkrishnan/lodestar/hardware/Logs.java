package io.github.rejatkrishnan.lodestar.hardware;

import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/** Keeps what happened during the last few runs, each one as a table that opens in a spreadsheet. */
public interface Logs {
    /** Writes itself down piece by piece, because all of it at once would take a lot of memory. */
    interface Table {
        void writeTo(Appendable out) throws IOException;

        /** It has been kept under this name. The thread that wrote it calls this. */
        default void kept(Logs where, String name) {}
    }

    /**
     * Keeps a table. It may be written on another thread, a little later.
     *
     * @param kind "run" or "tune"
     * @param opMode the name of the program, or an empty text
     */
    void save(String kind, String opMode, Table table);

    /** The last so many loops of a run are in its table. The default is enough for a whole match of driver control. */
    default int rows() {
        return 16000;
    }

    /** What was kept, the newest first, such as "2026-12-23-10-28-11-RED-far-side-run". */
    List<String> names();

    /** One of these tables, or null if it is gone. */
    String read(String name);

    /** Names a table so that the names sort by time. */
    static String nameNow(String kind, String opMode) {
        String simple = opMode.replaceAll("[^A-Za-z0-9]+", "-").replaceAll("^-|-$", "");
        return new SimpleDateFormat("yyyy-MM-dd-HH-mm-ss", Locale.US).format(new Date())
                + (simple.isEmpty() ? "" : "-" + simple) + "-" + kind;
    }
}
