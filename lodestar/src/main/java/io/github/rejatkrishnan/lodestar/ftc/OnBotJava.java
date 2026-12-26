package io.github.rejatkrishnan.lodestar.ftc;

import io.github.rejatkrishnan.lodestar.hardware.CodeFolder;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * The code that a team writes in its browser with FIRST's OnBot Java. It lies on the robot itself, so the path maker can change it there
 * and have FIRST's app build it. The comment at the top of FIRST's class OnBotJavaManager says what each of these files is for.
 */
final class OnBotJava extends CodeFolder {
    /** How long the app may take to begin before it is asked again, and until its build is done, in seconds. */
    private static final double TO_BEGIN = 2;
    double toEnd = 180;

    /** How the app writes down a mistake: "org/firstinspires/ftc/teamcode/Robot.java(12:5): ERROR: ';' expected". */
    private static final Pattern MESSAGE = Pattern.compile("(.+\\.java)\\((-?\\d+):-?\\d+\\): ([A-Z_]+): (.*)");

    private final File request, begun, ended, good, log;
    private boolean changed;
    private List<String> mistakes = Collections.emptyList();

    /** @param first FIRST's folder on the robot */
    OnBotJava(File first) {
        super(new File(first, "java/src"));
        request = new File(first, "java/control/buildRequest.txt");
        begun = new File(first, "java/status/buildStarted.txt");
        ended = new File(first, "java/status/buildComplete.txt");
        good = new File(first, "java/status/buildSuccessful.txt");
        log = new File(first, "java/status/buildLog.txt");
    }

    @Override
    public synchronized String write(String file, String before, String after) {
        String problem = super.write(file, before, after);
        if (problem == null) changed = true;
        return problem;
    }

    /** The old file stays until the new one is complete, because somebody may turn the robot off at any time. */
    @Override
    protected void save(File file, byte[] all) throws IOException {
        File fresh = new File(file.getPath() + ".new");
        put(fresh, all);
        if (fresh.renameTo(file)) return;
        fresh.delete();
        throw new IOException("the robot could not put the new file in its place");
    }

    private static void put(File file, byte[] all) throws IOException {
        try (FileOutputStream out = new FileOutputStream(file)) {
            out.write(all);
            out.getFD().sync();
        }
    }

    /** Builds the code first if it was changed here since the last time. That takes a few seconds. */
    @Override
    public synchronized List<String> mistakes() {
        if (changed) {
            mistakes = build();
            changed = false;
        }
        return mistakes;
    }

    /**
     * Has the app build everything, and waits until it is done. The app writes the time into each of its files. A new time means that
     * something has happened. Which time it is says nothing, because the Driver Station may set the robot's clock at any moment.
     */
    private List<String> build() {
        String oldEnd = text(ended), oldGood = text(good), oldStart = text(begun);
        boolean runs = false;
        long from = System.nanoTime(), asked = from - (long) (TO_BEGIN * 1e9);
        try {
            while (System.nanoTime() - from < toEnd * 1e9) {
                if (!runs) {
                    String end = text(ended), success = text(good);
                    runs = isNew(begun, oldStart);
                    if (!runs) {
                        oldEnd = end; // the app may still be busy with another build
                        oldGood = success;
                        if (System.nanoTime() - asked >= TO_BEGIN * 1e9) { // as long as it is busy, it forgets what it is asked
                            put(request, (System.currentTimeMillis() + " - the path maker has changed something").getBytes("UTF-8"));
                            asked = System.nanoTime();
                        }
                    }
                } else if (isNew(ended, oldEnd)) {
                    if (isNew(good, oldGood)) return Collections.emptyList();
                    Thread.sleep(300); // the app says that it is done a moment before it has written down all mistakes
                    return found();
                }
                Thread.sleep(100);
            }
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        } catch (IOException e) {
            return Collections.singletonList("The robot could not ask for a build: " + e.getMessage());
        }
        return Collections.singletonList("Nobody has built it. Press Build Everything in OnBot Java");
    }

    private static boolean isNew(File file, String before) {
        String now = text(file);
        return !now.isEmpty() && !now.equals(before);
    }

    /** What the app has written down about the build, one mistake for each file. */
    private List<String> found() {
        Map<String, String> first = new LinkedHashMap<>();
        String text = text(log), file = null;
        for (String line : text.split("\\r?\\n")) {
            Matcher m = MESSAGE.matcher(line);
            if (m.matches()) {
                file = m.group(3).equals("ERROR") && !first.containsKey(m.group(1)) ? m.group(1) : null;
                if (file != null) first.put(file, nameOf(file) + ", line " + m.group(2) + ": " + m.group(4).trim());
            } else if (file != null && line.startsWith(" ")) { // more about the same mistake
                first.put(file, first.get(file) + ", " + line.trim().replaceAll(" +", " "));
            } else {
                file = null;
            }
        }
        if (!first.isEmpty()) return new ArrayList<>(first.values());
        String why = text.trim();
        return Collections.singletonList("OnBot Java could not build it" + (why.isEmpty() ? "" : ": " + why.split("\\r?\\n")[0]));
    }

    private static String text(File file) {
        try {
            return new String(bytes(file), "UTF-8");
        } catch (IOException e) {
            return ""; // there was no build yet
        }
    }
}
