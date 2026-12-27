package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;
import com.qualcomm.robotcore.eventloop.opmode.OpModeRegistrar;
import io.github.rejatkrishnan.lodestar.Lodestar;
import io.github.rejatkrishnan.lodestar.Words;
import io.github.rejatkrishnan.lodestar.hardware.SafeFile;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.util.ArrayList;
import java.util.List;
import java.util.Properties;
import java.util.Set;
import java.util.TreeSet;
import org.firstinspires.ftc.robotcore.internal.opmode.OnBotJavaDeterminer;

/**
 * Takes in code edits without installing the app again, see docs/push.md. The laptop sends one small file with the team's own classes. From then on,
 * the programs on the Driver Station come from there. FIRST's classes, Lodestar's and those of other libraries stay as they are in the app. The file
 * counts until somebody installs the app again, also after the robot was switched off.
 *
 * <p>Teams don't need this class. It is public because FIRST's app looks for {@link #register}.
 */
public final class PushedCode {
    /** What the robot answers. The laptop knows them by these numbers, so they never change. */
    static final int IN = 1, LATER = 2, NEEDS_THE_APP = 3, BROKEN = 4, HERE = 5;

    /** If the app has ended this often in a row right after it took in a file, it leaves that file alone. */
    private static final int TOO_OFTEN = 3;

    /** If the app ends later than this, in milliseconds, it has another reason. */
    static volatile long proven = 10000;

    /** Sloth has this long, in milliseconds, see {@link #handsOver}. */
    static volatile long slothsTime = 10000;

    /** What is known about the file, next to it. */
    private static final String NOTE = "code.properties";

    private static final String OLD_CODE = "so the robot has the code from the last \"Run\" in Android Studio. Push again.";

    /** The classes that the programs come from, or null while they are those from the app. */
    private static TeamCode current;

    /** Comes in when the program ends that runs now. */
    private static volatile CodeFile waiting;

    /** The program between its START and its STOP. */
    private static volatile OpMode running;

    /** The app forgets it if nobody else holds on to it. */
    private static final OpModeManagerNotifier.Notifications LISTENER = new OpModeManagerNotifier.Notifications() {
        @Override
        public void onOpModePreInit(OpMode which) {}

        @Override
        public void onOpModePreStart(OpMode which) {
            if (FirstApp.now().active() != null) running = which; // the app also starts something of its own, which keeps the robot still
        }

        @Override
        public void onOpModePostStop(OpMode which) {
            running = null;
            FirstApp app = FirstApp.now();
            app.signOfOldCode(null);
            if (waiting != null) inBackground(() -> hasStopped(app));
        }
    };

    private PushedCode() {}

    /** What the laptop gets to know. */
    static final class Answer {
        final int code;
        final String text;

        Answer(int code, String text) {
            this.code = code;
            this.text = text;
        }
    }

    // ---- When the robot is switched on ----------------------------------------------------------------------------

    /**
     * FIRST's app calls this whenever it makes its list of programs: when it starts, and after "Restart Robot". That list has the programs from the
     * app. Nobody can press INIT before it is complete.
     */
    @OpModeRegistrar
    public static void register(OpModeManager manager) {
        try {
            if (OnBotJavaDeterminer.isExternalLibraries(PushedCode.class)) return; // somebody has uploaded Lodestar, so the app is not from a laptop
            FirstApp app = FirstApp.now();
            TeamCode its = app.sloth() == null ? lastPush(app) : null;
            inBackground(() -> {
                app.listen();
                app.tell(LISTENER);
                if (its != null) comesBack(app, its);
            });
        } catch (RuntimeException | LinkageError e) {
            // Without this, everything else still works.
        }
    }

    private static void inBackground(Runnable what) {
        Thread thread = new Thread(() -> {
            try {
                what.run();
            } catch (RuntimeException | Error e) {
                FirstApp.now().log(e, "Pushed code"); // an error that nobody catches would end the whole app
            }
        }, "Lodestar takes in code");
        thread.setDaemon(true);
        thread.start();
    }

    /** What somebody has pushed last, unless the app is newer. Null if the programs from the app are the ones to use. */
    private static synchronized TeamCode lastPush(FirstApp app) {
        if (current != null) return current;
        Properties note = note(app);
        String name = note.getProperty("file");
        if (name == null) return null;
        if (!app.installation().equals(note.getProperty("installation"))) {
            keep(app, null); // what the app has is newer
            return null;
        }
        int starts = number(note, "starts");
        if (starts >= TOO_OFTEN) {
            app.warn("The app has ended " + starts + " times right after it took in the code from your last push, " + OLD_CODE);
            return null;
        }
        try {
            note.setProperty("starts", String.valueOf(starts + 1)); // in case that this doesn't end well
            write(app, note);
            CodeFile file = new CodeFile(new File(app.ownFolder(), name));
            return new TeamCode(file, app.loader(file));
        } catch (IOException | RuntimeException | LinkageError e) {
            isUseless(app, e);
            return null;
        }
    }

    private static void isUseless(FirstApp app, Throwable e) {
        app.log(e, "Pushed code");
        app.warn("The code from your last push can't be used (" + e + "), " + OLD_CODE);
    }

    private static synchronized void comesBack(FirstApp app, TeamCode its) {
        boolean isNew = current == null;
        try {
            its.replaces(current, app);
        } catch (RuntimeException | LinkageError e) {
            isUseless(app, e);
            return;
        }
        current = its;
        Lodestar.codeIsFrom(its.from.time);
        if (!isNew) return;
        inBackground(() -> {
            try {
                Thread.sleep(proven);
                works(app, its);
            } catch (InterruptedException e) {
                // Then it has to prove itself again at the next start.
            }
        });
    }

    private static synchronized void works(FirstApp app, TeamCode its) {
        if (current != its) return; // there was another push since then
        Properties note = note(app);
        note.setProperty("starts", "0");
        write(app, note);
    }

    // ---- When a laptop sends something ----------------------------------------------------------------------------

    /**
     * Hears from one laptop. It says in a line of text how many bytes follow, and then sends them: a file with code. With 0 bytes it only asks who is
     * there. The answer is a line with one of the numbers above, and then the text for the person at the laptop. None of this ever changes, because
     * the laptop and the robot may have different versions.
     */
    static void hear(FirstApp app, InputStream in, OutputStream out) throws IOException {
        StringBuilder line = new StringBuilder();
        for (int c; (c = in.read()) != '\n'; line.append((char) c)) {
            if (c < 0 || line.length() > 20) return; // nobody whom we know
        }
        Answer answer;
        try {
            byte[] all = new byte[Integer.parseInt(line.toString().trim())];
            for (int n = 0, more; n < all.length; n += more) {
                more = in.read(all, n, all.length - n);
                if (more < 0) return; // the cable has come off
            }
            answer = all.length == 0 ? new Answer(HERE, String.valueOf(app.parts())) : take(app, all);
        } catch (RuntimeException | Error e) {
            app.log(e, "Pushed code");
            answer = new Answer(BROKEN, "The robot could not take in your code: " + e);
        }
        out.write((answer.code + "\n" + answer.text).getBytes("UTF-8"));
        out.flush();
    }

    /** Takes in a file from a laptop. */
    static synchronized Answer take(FirstApp app, byte[] all) {
        CodeFile code;
        try {
            Properties note = note(app);
            int number = number(note, "number") + 1;
            note.setProperty("number", String.valueOf(number));
            write(app, note);
            File own = new File(app.ownFolder(), "code-" + number + ".jar"); // never the name of an older one, which Android may still know
            SafeFile.write(own, all);
            code = new CodeFile(own);
            String parts = app.parts();
            if (parts == null || !parts.equals(code.parts)) {
                own.delete();
                return new Answer(NEEDS_THE_APP, "The app on the robot has other libraries, settings or sensor drivers than your project.");
            }
            File sloth = app.sloth();
            if (sloth != null) return handsOver(app, code, new File(sloth, "lodestar-" + number + ".jar"), all);
        } catch (IOException e) {
            return new Answer(BROKEN, "The robot could not save your code: " + e.getMessage());
        }
        if (running != null) {
            String name = app.activeName();
            keep(app, code); // also if somebody switches the robot off meanwhile
            waiting = code;
            if (running != null) return new Answer(LATER, "\"" + name + "\" is running. Your code comes in as soon as it stops.");
            waiting = null; // it has just stopped
        }
        return comesIn(app, code);
    }

    /** The programs belong to Sloth in this app, see there. */
    private static Answer handsOver(FirstApp app, CodeFile code, File file, byte[] all) throws IOException {
        code.file.delete();
        if (!file.getParentFile().isDirectory() && !file.getParentFile().mkdirs()) throw new IOException("There is no " + file.getParent());
        try (OutputStream out = new FileOutputStream(file)) { // it waits for a new file with this very name, so this can't have another one first
            out.write(all);
        }
        String name = app.activeName();
        if (name != null) return new Answer(LATER, "\"" + name + "\" is still on. Your code comes in as soon as somebody presses STOP.");
        try {
            for (int i = 0; i < slothsTime / 50; i++) {
                if (app.slothUses(file)) {
                    Lodestar.codeIsFrom(code.time);
                    return new Answer(IN, "Your code is on the robot. Sloth has taken it in, a library that is also in your project.");
                }
                Thread.sleep(50);
            }
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
        return new Answer(BROKEN, "Sloth, a library that is also in your project, does not take in your code. Use \"Run\" in Android Studio.");
    }

    /** A program has ended, and somebody has pushed something while it was running. */
    private static synchronized void hasStopped(FirstApp app) {
        CodeFile code = waiting;
        waiting = null;
        if (code == null) return;
        Answer answer = comesIn(app, code);
        if (answer.code != IN) app.warn(answer.text);
    }

    private static Answer comesIn(FirstApp app, CodeFile code) {
        TeamCode its;
        TeamCode.Change change;
        try {
            its = new TeamCode(code, app.loader(code));
            change = its.replaces(current, app);
        } catch (RuntimeException | LinkageError e) {
            app.log(e, "Pushed code");
            keep(app, current == null ? null : current.from);
            return new Answer(BROKEN, "The robot can't use this code (" + e + "), so it keeps the code that it had.");
        }
        current = its;
        Lodestar.codeIsFrom(code.time);
        keep(app, code);
        app.say("New code is on the robot (" + code.time + ").");

        List<String> says = new ArrayList<>();
        says.add("Your code is on the robot.");
        String now = app.activeName();
        if (now != null) {
            String old = "\"" + now + "\" still has the code from before your push. Press STOP, then INIT.";
            app.signOfOldCode(old);
            says.add(old);
        }
        if (!change.fresh.isEmpty()) says.add("New on the Driver Station: " + Words.list(quoted(change.fresh), " and ") + ".");
        if (!change.gone.isEmpty()) says.add("Not there any more: " + Words.list(quoted(change.gone), " and ") + ".");
        says.addAll(its.problems);
        StringBuilder text = new StringBuilder();
        for (String each : says) text.append(text.length() == 0 ? "" : "\n").append(each);
        return new Answer(IN, text.toString());
    }

    private static Set<String> quoted(Set<String> names) {
        Set<String> all = new TreeSet<>();
        for (String each : names) all.add("\"" + each + "\"");
        return all;
    }

    // ---- What the robot keeps -------------------------------------------------------------------------------------

    /** This is the file to use from now on, also after the robot was switched off. Null stands for the code in the app. Others can go. */
    private static void keep(FirstApp app, CodeFile code) {
        Properties note = note(app);
        note.remove("file");
        if (code != null) {
            note.setProperty("file", code.file.getName());
            note.setProperty("installation", app.installation());
            note.setProperty("starts", "0");
        }
        write(app, note);
        File[] all = app.ownFolder().listFiles();
        if (all == null) return;
        for (File each : all) {
            String name = each.getName();
            boolean isNeeded = code != null && name.startsWith(without(code.file.getName())) || current != null && name.startsWith(
                    without(current.from.file.getName()));
            if (name.startsWith("code-") && !isNeeded) each.delete();
        }
    }

    /** What the names of a file and of everything that Android has made from it have in common, such as "code-7.". */
    private static String without(String name) {
        return name.substring(0, name.indexOf('.') + 1);
    }

    private static Properties note(FirstApp app) {
        Properties note = new Properties();
        File file = new File(app.ownFolder(), NOTE);
        if (!file.exists()) return note;
        try (InputStream in = new FileInputStream(file)) {
            note.load(in);
        } catch (IOException | IllegalArgumentException e) {
            app.log(e, "Pushed code");
            return new Properties();
        }
        return note;
    }

    private static void write(FirstApp app, Properties note) {
        try {
            ByteArrayOutputStream out = new ByteArrayOutputStream();
            note.store(out, "The code that somebody has pushed to this robot");
            SafeFile.write(new File(app.ownFolder(), NOTE), out.toByteArray());
        } catch (IOException e) {
            app.log(e, "Pushed code");
            app.warn("The robot could not save which code it has. After it was switched off, it has the code from the last \"Run\" in Android Studio.");
        }
    }

    private static int number(Properties note, String name) {
        try {
            return Integer.parseInt(note.getProperty(name, "0"));
        } catch (NumberFormatException e) {
            return 0;
        }
    }

    /** For tests: the app starts anew. */
    static synchronized void startOver() {
        current = null;
        waiting = null;
        running = null;
        Lodestar.codeIsFrom(null);
    }
}
