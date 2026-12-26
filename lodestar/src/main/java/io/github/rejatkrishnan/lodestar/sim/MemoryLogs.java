package io.github.rejatkrishnan.lodestar.sim;

import io.github.rejatkrishnan.lodestar.hardware.Logs;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

/** Keeps the last few simulated runs in memory. */
public final class MemoryLogs implements Logs {
    private final int most;
    private final List<String> names = new ArrayList<>(), tables = new ArrayList<>(); // the newest first

    /** @param most how many to keep */
    public MemoryLogs(int most) {
        this.most = most;
    }

    @Override
    public void save(String kind, String opMode, Table table) {
        StringBuilder text = new StringBuilder();
        try {
            table.writeTo(text);
        } catch (IOException e) {
            throw new IllegalStateException(e); // memory has no such trouble
        }
        table.kept(this, add(kind, opMode, text.toString()));
    }

    private synchronized String add(String kind, String opMode, String table) {
        String name = Logs.nameNow(kind, opMode);
        for (int i = 2; names.contains(name); i++) name = Logs.nameNow(kind, opMode + " " + i); // two within a second
        names.add(0, name);
        tables.add(0, table);
        if (names.size() > most) {
            names.remove(most);
            tables.remove(most);
        }
        return name;
    }

    @Override
    public synchronized List<String> names() {
        return new ArrayList<>(names);
    }

    @Override
    public synchronized String read(String name) {
        int i = names.indexOf(name);
        return i < 0 ? null : tables.get(i);
    }
}
