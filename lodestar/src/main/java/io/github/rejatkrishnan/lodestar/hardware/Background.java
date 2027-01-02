package io.github.rejatkrishnan.lodestar.hardware;

import java.util.concurrent.LinkedBlockingQueue;
import java.util.concurrent.ThreadPoolExecutor;
import java.util.concurrent.TimeUnit;
import java.util.function.Consumer;

/** Work that goes on beside the robot's loops. */
public final class Background {
    private static final ThreadPoolExecutor WORKER = worker("Lodestar saves", Thread.NORM_PRIORITY);
    private static final ThreadPoolExecutor THINKER = worker("Lodestar thinks", Thread.MIN_PRIORITY);

    private Background() {}

    private static ThreadPoolExecutor worker(String name, int priority) {
        return new ThreadPoolExecutor(0, 1, 5, TimeUnit.SECONDS, new LinkedBlockingQueue<>(), work -> {
            Thread thread = new Thread(work, name);
            thread.setDaemon(true);
            thread.setPriority(priority);
            return thread;
        });
    }

    /** Works something out that takes its time, as long as nothing more important is to be done. It has to catch its own mistakes. */
    public static void think(Runnable work) {
        THINKER.execute(work);
    }

    /**
     * Writes a file: one after another, in the order in which somebody has asked for them.
     *
     * @param failed hears in words why something did not work, or null once it has. This comes from another thread.
     */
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
