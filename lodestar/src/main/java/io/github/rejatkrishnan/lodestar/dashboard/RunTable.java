package io.github.rejatkrishnan.lodestar.dashboard;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/** The log of a run, read back from its file. Logs of older versions work, too. They only have fewer columns. */
final class RunTable {
    /** Something that happened during the run. */
    static final class Event {
        final int row;

        /**
         * "begin", "did", "done", "stopped", "time up", "gave up", "refused", "START", "READY", "WAIT", "position set", "was off",
         * "new way", "answers" or "warning". A command can also end with a reason of its own, such as "no wall".
         */
        final String verb;

        /**
         * What a command belongs to, such as "drive", and its name. Or "hub" with the name of a hub, and what is wrong with that. Or "gamepad1"
         * and a button that begins and ends to be pressed.
         */
        final String lane, what;

        Event(int row, String verb, String lane, String what) {
            this.row = row;
            this.verb = verb;
            this.lane = lane;
            this.what = what;
        }
    }

    /** A mechanism, and its columns. Those that it does not have are null. */
    static final class Part {
        final String name;

        /** "wheel", "arm", "lift", "turret", "roller", "servo" or "sensor". Empty in older logs. */
        String kind = "";

        float[] value, goal, power, ready;

        Part(String name) {
            this.name = name;
        }
    }

    /** The version of Lodestar and the program that wrote it, or empty texts. */
    final String version, opMode;

    /** The robot's size, or NaN. */
    final double length, width, height;

    /** True if the robot has plain wheels instead of mecanum wheels, and if only one motor turns those on a side. */
    final boolean plainWheels, twoMotors;

    final int rows;
    final List<Event> events = new ArrayList<>();
    final List<Part> parts = new ArrayList<>();
    private final List<String> titles;
    private final float[][] columns;

    private final String text;
    private int at;

    /** @throws IllegalArgumentException with what to tell people, if it is not the log of a run */
    RunTable(String text) {
        this.text = text;
        titles = titles();
        if (!titles.containsAll(Arrays.asList("seconds", "x", "y", "heading", "mode", "volts"))) {
            throw new IllegalArgumentException("This is not the log of a run. Those have names that end with \"run.csv\".");
        }
        int most = 0;
        for (int i = at; i < text.length(); i++) if (text.charAt(i) == '\n') most++;
        float[][] all = new float[titles.size()][most + 1];
        int happened = titles.indexOf("event"), n = 0;
        while (at < text.length()) if (row(all, n, happened)) n++;
        rows = n;
        if (rows < 2) throw new IllegalArgumentException("This log is empty.");
        for (int i = 0; i < all.length; i++) all[i] = Arrays.copyOf(all[i], rows);
        columns = all;

        int wrote = titles.size();
        for (int i = 0; i < titles.size(); i++) if (titles.get(i).startsWith("Lodestar ")) wrote = i;
        version = wrote < titles.size() ? titles.get(wrote).substring("Lodestar ".length()) : "";
        opMode = wrote + 1 < titles.size() ? titles.get(wrote + 1) : "";
        String[] size = wrote + 2 < titles.size() ? titles.get(wrote + 2).split(" ") : new String[0];
        length = size.length > 2 ? number(size[0], 0, size[0].length()) : Double.NaN;
        width = size.length > 2 ? number(size[2], 0, size[2].length()) : Double.NaN;
        height = size.length > 4 ? number(size[4], 0, size[4].length()) : Double.NaN;
        findParts(happened < 0 ? wrote : happened);
        boolean plain = false, two = false;
        if (wrote + 3 < titles.size()) {
            for (String each : titles.get(wrote + 3).split("; ")) {
                two |= each.equals("drive wheels: plain with 2 motors");
                plain |= two || each.equals("drive wheels: plain");
                for (Part p : parts) if (each.startsWith(p.name + ": ")) p.kind = each.substring(p.name.length() + 2);
            }
        }
        plainWheels = plain;
        twoMotors = two;
    }

    /** One of the columns, or null if this log does not have it. */
    float[] column(String title) {
        int i = titles.indexOf(title);
        return i < 0 ? null : columns[i];
    }

    /** The same, or one with this value everywhere. */
    float[] column(String title, float otherwise) {
        float[] found = column(title);
        if (found != null) return found;
        float[] same = new float[rows];
        Arrays.fill(same, otherwise);
        return same;
    }

    // ---- Reading ---------------------------------------------------------------------------------------

    private List<String> titles() {
        int end = text.indexOf('\n');
        if (end < 0) end = text.length();
        List<String> all = new ArrayList<>();
        int from = text.startsWith("\uFEFF") ? 1 : 0; // some programs put this in front
        for (String each : text.substring(from, end).trim().split(",", -1)) all.add(each.trim());
        at = Math.min(text.length(), end + 1);
        return all;
    }

    /** Reads one line. Returns false if it is not a whole one. */
    private boolean row(float[][] into, int row, int happened) {
        int cell = 0;
        boolean whole = true;
        while (true) {
            int from = at;
            String quoted = null;
            if (at < text.length() && text.charAt(at) == '"') quoted = quoted();
            while (at < text.length() && text.charAt(at) != ',' && text.charAt(at) != '\n') at++;
            if (cell == happened) {
                if (whole) happened(row, quoted != null ? quoted : text.substring(from, at).trim());
            } else if (cell < into.length) {
                into[cell][row] = number(text, from, at);
            }
            if (cell == 0) whole = !Float.isNaN(into[0][row]);
            cell++;
            boolean more = at < text.length() && text.charAt(at) == ',';
            at++;
            if (!more) return whole && cell >= Math.min(into.length, 20);
        }
    }

    private String quoted() {
        StringBuilder b = new StringBuilder();
        for (at++; at < text.length(); at++) {
            char c = text.charAt(at);
            if (c == '"') {
                if (at + 1 >= text.length() || text.charAt(at + 1) != '"') break;
                at++;
            }
            b.append(c);
        }
        at++;
        return b.toString();
    }

    /** Takes the events of a row apart, such as "START | begin [launcher] launcher spin". */
    private void happened(int row, String all) {
        if (all.isEmpty()) return;
        for (String each : all.split(" \\| ")) {
            int open = each.indexOf(" ["), close = each.indexOf("] ");
            if (each.startsWith("warning: ")) {
                events.add(new Event(row, "warning", "", each.substring("warning: ".length())));
            } else if (open > 0 && close > open) {
                String lane = each.substring(open + 2, close);
                events.add(new Event(row, each.substring(0, open), lane, each.substring(close + 2)));
            } else {
                events.add(new Event(row, each, "", ""));
            }
        }
    }

    /** A number with a sign and a point, much faster than Float.parseFloat. NaN if there is none. */
    private static float number(String s, int from, int to) {
        while (from < to && s.charAt(from) <= ' ') from++;
        while (to > from && s.charAt(to - 1) <= ' ') to--;
        if (from == to) return Float.NaN;
        boolean minus = s.charAt(from) == '-';
        long digits = 0;
        double unit = 1;
        boolean behind = false;
        for (int i = minus ? from + 1 : from; i < to; i++) {
            char c = s.charAt(i);
            if (c >= '0' && c <= '9' && digits < Long.MAX_VALUE / 20) {
                digits = 10 * digits + c - '0';
                if (behind) unit *= 10;
            } else if (c == '.' && !behind) {
                behind = true;
            } else {
                try {
                    return Float.parseFloat(s.substring(from, to));
                } catch (NumberFormatException e) {
                    return Float.NaN;
                }
            }
        }
        double value = digits / unit;
        return (float) (minus ? -value : value);
    }

    /** The mechanisms come between the driving and what happened, each as "arm", "arm goal", "arm power" and "arm ready". */
    private void findParts(int end) {
        int from = 0;
        for (String last : new String[] {"volts", "motorsMs", "sureToInches", "realHeading"}) {
            from = Math.max(from, titles.indexOf(last) + 1);
        }
        Part part = null;
        for (int i = from; i < Math.min(end, titles.size()); i++) {
            String title = titles.get(i);
            if (title.isEmpty()) continue;
            if (part != null && title.equals(part.name + " goal")) part.goal = columns[i];
            else if (part != null && title.equals(part.name + " power")) part.power = columns[i];
            else if (part != null && title.equals(part.name + " ready")) part.ready = columns[i];
            else {
                boolean roller = title.endsWith(" power");
                parts.add(part = new Part(roller ? title.substring(0, title.length() - " power".length()) : title));
                if (roller) part.power = columns[i];
                else part.value = columns[i];
            }
        }
    }
}
