package io.github.rejatkrishnan.lodestar.dashboard;

import java.util.LinkedHashMap;
import java.util.Map;

/**
 * Passes messages from the robot's thread to the threads that talk to browsers. It keeps only the newest
 * message of each kind, so a slow connection falls behind without holding up the robot.
 */
final class Hub {
    private static final class Entry {
        String data;
        long version;
    }

    private final Map<String, Entry> newest = new LinkedHashMap<>();
    private long version;
    private int watchers;

    synchronized void publish(String kind, String data) {
        Entry e = newest.get(kind);
        if (e == null) {
            e = new Entry();
            newest.put(kind, e);
        }
        e.data = data;
        e.version = ++version;
        if (kind.equals("state")) newest.remove("ended");
        notifyAll();
    }

    synchronized void publishInfo(String data) {
        publish("info", data);
    }

    /** Pages that are opened from now on do not hear of this any more. */
    synchronized void forget(String kind) {
        newest.remove(kind);
    }

    synchronized boolean watched() {
        return watchers > 0;
    }

    synchronized void watch(int change) {
        watchers += change;
    }

    /**
     * Waits for anything newer than {@code since}, and writes it in the format browsers expect.
     *
     * @return the new version, or {@code since} if nothing happened for a while
     */
    synchronized long next(long since, StringBuilder out) throws InterruptedException {
        if (version <= since) wait(2000);
        return newer(since, out);
    }

    /** The same without waiting. */
    synchronized long newer(long since, StringBuilder out) {
        for (Map.Entry<String, Entry> e : newest.entrySet()) {
            if (e.getValue().version > since) {
                out.append("event: ").append(e.getKey()).append("\ndata: ").append(e.getValue().data).append("\n\n");
            }
        }
        return version;
    }
}
