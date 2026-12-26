package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.robotcore.util.RobotLog;
import io.github.rejatkrishnan.lodestar.hardware.Logs;
import io.github.rejatkrishnan.lodestar.sim.MemoryLogs;
import java.io.BufferedWriter;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

/** Keeps the logs of the last runs as files on the hub, and those of the last few dry runs in memory. */
final class FtcLogs implements Logs {
    private static final File FOLDER = new File(AppUtil.FIRST_FOLDER, "lodestar/logs");
    private static final String END = ".csv";

    /** A long run takes about 3 MB, and a hub has room for thousands of those. */
    private static final int KEPT = 40;

    /** A dry run says nothing about the real robot, so it doesn't push the logs of real runs out of the folder. */
    private static final MemoryLogs DRY_RUNS = new MemoryLogs(3);

    /** Rows of a dry run. They have to fit into the memory of the app, and this is enough for a minute. */
    private static final int DRY_ROWS = 6000;

    private interface Work {
        void run() throws IOException;
    }

    /** Works in the background, because the Driver Station does not wait long for a program to end. */
    private static void later(Work work) {
        Thread writer = new Thread(() -> {
            try {
                work.run();
            } catch (IOException | RuntimeException | OutOfMemoryError e) { // none of them may end the whole app
                RobotLog.ee("Lodestar", e, "could not save the log");
            }
        }, "Lodestar log");
        writer.setPriority(Thread.MIN_PRIORITY);
        writer.start();
    }

    @Override
    public void save(String kind, String opMode, Table table) {
        File file = new File(FOLDER, Logs.nameNow(kind, opMode) + END);
        later(() -> {
            FOLDER.mkdirs();
            List<String> old = files();
            for (int i = KEPT - 1; i < old.size(); i++) new File(FOLDER, old.get(i)).delete();
            File unfinished = new File(FOLDER, file.getName() + ".part");
            try (FileOutputStream bytes = new FileOutputStream(unfinished)) {
                Writer out = new BufferedWriter(new OutputStreamWriter(bytes, "UTF-8"));
                table.writeTo(out);
                out.flush();
                bytes.getFD().sync(); // after a match, people switch the robot off soon
            }
            if (!unfinished.renameTo(file)) throw new IOException("could not rename " + unfinished);
            table.kept(this, file.getName().substring(0, file.getName().length() - END.length()));
        });
    }

    /** The same list of logs for a dry run. What it adds only stays until the app ends. */
    static Logs ofDryRuns() {
        FtcLogs all = new FtcLogs();
        return new Logs() {
            @Override
            public void save(String kind, String opMode, Table table) {
                later(() -> DRY_RUNS.save(kind, opMode, table));
            }

            @Override
            public int rows() {
                return DRY_ROWS;
            }

            @Override
            public List<String> names() {
                return all.names();
            }

            @Override
            public String read(String name) {
                return all.read(name);
            }
        };
    }

    /** All files, the newest first. Their names begin with the time. */
    private static List<String> files() {
        String[] all = FOLDER.list();
        if (all == null) return Collections.emptyList();
        Arrays.sort(all, Collections.reverseOrder());
        return Arrays.asList(all);
    }

    @Override
    public List<String> names() {
        List<String> names = DRY_RUNS.names();
        for (String each : files()) if (each.endsWith(END)) names.add(each.substring(0, each.length() - END.length()));
        Collections.sort(names, Collections.reverseOrder());
        return names;
    }

    @Override
    public String read(String name) {
        String dry = DRY_RUNS.read(name);
        if (dry != null) return dry;
        if (!names().contains(name)) return null;
        File file = new File(FOLDER, name + END);
        byte[] all = new byte[(int) file.length()];
        try (InputStream in = new FileInputStream(file)) {
            int at = 0;
            for (int n = 0; n >= 0 && at < all.length; at += Math.max(0, n)) n = in.read(all, at, all.length - at);
            return new String(all, 0, at, "UTF-8");
        } catch (IOException e) {
            RobotLog.ee("Lodestar", e, "could not read the log");
            return null;
        }
    }
}
