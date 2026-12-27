package io.github.rejatkrishnan.lodestar.hardware;

import java.util.concurrent.LinkedBlockingQueue;
import java.util.concurrent.ThreadPoolExecutor;
import java.util.concurrent.TimeUnit;
import java.util.function.Consumer;

/** Writes files while the robot goes on with its loops: one after another, in the order in which somebody has asked for them. */
public final class Background {
    private static final ThreadPoolExecutor WORKER = new ThreadPoolExecutor(0, 1, 5, TimeUnit.SECONDS, new LinkedBlockingQueue<>(), work -> {
        Thread thread = new Thread(work, "Lodestar saves");
        thread.setDaemon(true);
        return thread;
    });

    private Background() {}

    /** @param failed hears in words why something did not work, or null once it has. This comes from another thread. */
    public static void run(Runnable work, Consumer<String> failed) {
        WORKER.execute(() -> {
            String why = null;
            try {
                work.run();
            } catch (RuntimeException e) {
                why = e.getMessage() == null ? e.toString() : e.getMessage();
            }
            failed.accept(why);
        });
    }
}
