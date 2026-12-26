package io.github.rejatkrishnan.lodestar.ftc;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import java.util.Arrays;
import java.util.Collections;
import org.junit.After;
import org.junit.Before;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

/**
 * The path maker saves into a team's OnBot Java files and has the robot build them. This test plays FIRST's app: it looks for a request,
 * and writes the same files as the app.
 */
public class OnBotJavaTest {
    private static final String TEAM = "org/firstinspires/ftc/teamcode/", ROBOT = TEAM + "Robot.java";

    @Rule
    public final TemporaryFolder sdcard = new TemporaryFolder();

    private OnBotJava code;
    private Thread app;
    private int builds;
    private long clock = 1_000_000; // the robot's own clock, in seconds
    private long clockStep = 1;
    private volatile double busy; // the app is still building something else for so many seconds
    private volatile String mistakes = "";

    @Before
    public void make() throws IOException {
        for (String folder : new String[] {"java/src/" + TEAM, "java/control", "java/status"}) {
            assertTrue(new File(sdcard.getRoot(), folder).mkdirs());
        }
        put("java/src/" + ROBOT, "class Robot {}");
        code = new OnBotJava(sdcard.getRoot());
        app = new Thread(this::play);
        app.setDaemon(true);
    }

    @After
    public void end() {
        app.interrupt();
    }

    private void put(String file, String text) throws IOException {
        try (FileOutputStream out = new FileOutputStream(new File(sdcard.getRoot(), file))) {
            out.write(text.getBytes(StandardCharsets.UTF_8));
        }
    }

    private String get(String file) throws IOException {
        File from = new File(sdcard.getRoot(), file);
        if (!from.exists()) return "";
        StringBuilder all = new StringBuilder();
        try (InputStreamReader in = new InputStreamReader(new FileInputStream(from), StandardCharsets.UTF_8)) {
            for (int c = in.read(); c >= 0; c = in.read()) all.append((char) c);
        }
        return all.toString();
    }

    private void status(String file, String text) throws IOException {
        put("java/status/" + file + ".txt", String.format("2026-12-26T%010d+0000%n%s%n", clock += clockStep, text));
    }

    private void play() {
        try {
            String before = get("java/control/buildRequest.txt");
            while (true) {
                Thread.sleep(10);
                if (busy > 0) {
                    Thread.sleep((long) (1000 * busy));
                    busy = 0;
                    before = get("java/control/buildRequest.txt"); // whoever asked in the meantime has asked for nothing
                    status("buildSuccessful", "last successful build finished");
                    status("buildComplete", "build completed");
                }
                String now = get("java/control/buildRequest.txt");
                if (now.equals(before) || now.isEmpty()) continue;
                before = now;
                put("java/status/buildLog.txt", "");
                status("buildStarted", "build started");
                Thread.sleep(150);
                builds++;
                if (mistakes.isEmpty()) status("buildSuccessful", "last successful build finished");
                status("buildComplete", "build completed");
                Thread.sleep(50);
                put("java/status/buildLog.txt", mistakes);
            }
        } catch (InterruptedException | IOException e) {
            // The test is over.
        }
    }

    private void change(String after) {
        assertNull(code.write(ROBOT, code.read(ROBOT), after));
    }

    @Test
    public void savesAndBuilds() throws IOException {
        app.start();
        assertEquals("nothing has changed yet", Collections.<String>emptyList(), code.mistakes());
        assertEquals(0, builds);
        for (int i = 1; i <= 3; i++) {
            change("class Robot { int a = " + i + "; }");
            assertEquals("class Robot { int a = " + i + "; }", get("java/src/" + ROBOT));
            assertEquals(Collections.<String>emptyList(), code.mistakes());
            assertEquals(i, builds);
        }
        assertEquals(Collections.<String>emptyList(), code.mistakes());
        assertEquals("built already", 3, builds);
        assertFalse(new File(sdcard.getRoot(), "java/src/" + ROBOT + ".new").exists());
    }

    @Test
    public void saysWhatIsWrong() {
        app.start();
        change("class Robot { Pth a; }");
        mistakes = TEAM + "Robot.java(12:9): ERROR: cannot find symbol\n"
                + "  symbol:   class Pth\n"
                + "  location: class org.firstinspires.ftc.teamcode.Robot\n"
                + TEAM + "Robot.java(14:9): ERROR: ';' expected\n"
                + "  not this one, the first says enough\n"
                + TEAM + "autos/Left.java(3:1): WARNING: old\n"
                + "  nobody has to see this\n"
                + TEAM + "autos/Left.java(-1:-1): ERROR: class Lft is public, should be declared in a file named Lft.java\n";
        assertEquals(Arrays.asList(
                "Robot.java, line 12: cannot find symbol, symbol: class Pth, location: class org.firstinspires.ftc.teamcode.Robot",
                "Left.java, line -1: class Lft is public, should be declared in a file named Lft.java"), code.mistakes());
        mistakes = "";
        change("class Robot { Path a; }");
        assertEquals(Collections.<String>emptyList(), code.mistakes());
        assertEquals(2, builds);
    }

    @Test
    public void saysWhenTheAppFailsWithoutAReason() {
        app.start();
        change("class Robot { }");
        mistakes = "\n";
        assertEquals(Collections.singletonList("OnBot Java could not build it"), code.mistakes());
        change("class Robot {  }");
        mistakes = "java.lang.OutOfMemoryError\n  more\n";
        assertEquals(Collections.singletonList("OnBot Java could not build it: java.lang.OutOfMemoryError"), code.mistakes());
    }

    /** The app forgets what it is asked while it builds something else. */
    @Test
    public void asksAgain() throws IOException {
        status("buildStarted", "build started");
        busy = 1;
        app.start();
        change("class Robot { }");
        assertEquals(Collections.<String>emptyList(), code.mistakes());
        assertEquals(1, builds);
    }

    /** The robot has no clock of its own. The Driver Station sets it, maybe in the middle of a build. */
    @Test
    public void copesWithAClockThatGoesBack() throws IOException {
        for (String each : new String[] {"buildStarted", "buildSuccessful", "buildComplete"}) status(each, "long ago");
        clockStep = -1000;
        app.start();
        change("class Robot { }");
        assertEquals(Collections.<String>emptyList(), code.mistakes());
        assertEquals(1, builds);
        change("class Robot {  }");
        mistakes = TEAM + "Robot.java(1:1): ERROR: no\n";
        assertEquals(Collections.singletonList("Robot.java, line 1: no"), code.mistakes());
    }

    @Test
    public void givesUpWhenNobodyBuilds() {
        code.toEnd = 0.5;
        change("class Robot { }");
        assertEquals(Collections.singletonList("Nobody has built it. Press Build Everything in OnBot Java"), code.mistakes());
    }
}
