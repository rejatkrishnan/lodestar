package io.github.rejatkrishnan.lodestar.ftc;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;
import static org.junit.Assume.assumeTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import io.github.rejatkrishnan.lodestar.Lodestar;
import java.io.ByteArrayInputStream;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.IOException;
import java.net.URI;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.TreeSet;
import java.util.concurrent.Callable;
import java.util.zip.ZipEntry;
import java.util.zip.ZipOutputStream;
import javax.tools.DiagnosticCollector;
import javax.tools.FileObject;
import javax.tools.ForwardingJavaFileManager;
import javax.tools.JavaCompiler;
import javax.tools.JavaFileManager;
import javax.tools.JavaFileObject;
import javax.tools.SimpleJavaFileObject;
import javax.tools.StandardJavaFileManager;
import javax.tools.ToolProvider;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMetaAndClass;
import org.junit.After;
import org.junit.Before;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

/** Somebody edits code on a laptop and pushes it to the robot. These tests compile the team's code while they run. */
public class PushedCodeTest {
    private static final String TEAM = "org.firstinspires.ftc.teamcode.";

    @Rule
    public final TemporaryFolder hub = new TemporaryFolder();

    private final PretendApp app = new PretendApp();

    /** The code on the laptop: names of classes, and what is in them. */
    private final Map<String, String> code = new LinkedHashMap<>();

    /** Classes that the laptop leaves to the app. */
    private final List<String> forTheApp = new ArrayList<>();

    /** A program of a library. The team's code puts it on the list. */
    public static class LibraryProgram extends OpMode {
        @Override
        public void init() {
            telemetry.addLine("from a library");
        }

        @Override
        public void loop() {}
    }

    @Before
    public void aTeamInstallsItsApp() throws Exception {
        assumeTrue("This needs a Java compiler, which a robot doesn't have", hasCompiler());
        app.folder = hub.newFolder("own");
        FirstApp.another = app;
        code.put("Numbers", "class Numbers { static String says() { return \"first\"; } }");
        code.put("Score", "@Autonomous(name = \"Score RED\", group = \"Match\", preselectTeleOp = \"Drive\") " + program("Score", "Numbers.says()"));
        code.put("Drive", "@TeleOp " + program("Drive", "\"drives\""));
        install("Monday");
    }

    @After
    public void everythingIsAsBefore() throws InterruptedException {
        app.close();
        PushedCode.startOver();
        PushedCode.proven = 10000;
        PushedCode.slothsTime = 10000;
        FirstApp.another = null;
    }

    private static boolean hasCompiler() {
        try {
            return ToolProvider.getSystemJavaCompiler() != null;
        } catch (LinkageError e) {
            return false; // Android
        }
    }

    private static String program(String name, String says) {
        return "public class " + name + " extends OpMode { public void init() { telemetry.addLine(" + says + "); } public void loop() {} }";
    }

    // ---- The robot ------------------------------------------------------------------------------------------------

    /** Installs the app with the code as it is now, and starts it. */
    private void install(String when) throws Exception {
        Map<String, byte[]> all = compile();
        app.installation = when;
        app.classes = new ClassLoader(getClass().getClassLoader()) {
            @Override
            protected Class<?> findClass(String name) throws ClassNotFoundException {
                byte[] its = all.get(name);
                if (its == null) throw new ClassNotFoundException(name);
                return defineClass(name, its, 0, its.length);
            }
        };
        switchOn();
    }

    /** The app starts. */
    private void switchOn() throws Exception {
        PushedCode.startOver();
        restartRobot();
    }

    /** What FIRST's app does at its start, and when somebody chooses "Restart Robot": it only knows the programs that are in the app. */
    private void restartRobot() throws Exception {
        synchronized (app.list) {
            app.list.clear();
            app.instances.clear();
            OpModeMeta still = new OpModeMeta.Builder().setName("$Stop$Robot$").setFlavor(OpModeMeta.Flavor.SYSTEM)
                    .setSystemOpModeBaseDisplayName("Stop Robot").build();
            put(still, LibraryProgram.class);
            put("Some Library", LibraryProgram.class);
            put("Score RED", app.classes.loadClass(TEAM + "Score"));
            put("Drive", app.classes.loadClass(TEAM + "Drive"));
        }
        int before = app.inboxes;
        PushedCode.register(null);
        until("the robot listens", () -> app.inboxes > before && !isBusy());
    }

    private void put(String name, Class<?> its) {
        put(new OpModeMeta.Builder().setName(name).setFlavor(OpModeMeta.Flavor.TELEOP).build(), its);
    }

    @SuppressWarnings("unchecked")
    private void put(OpModeMeta what, Class<?> its) {
        app.list.put(what.name, new OpModeMetaAndClass(what, (Class<OpMode>) its));
    }

    /** Whether some thread takes in code right now. The one that only waits until the code has proven itself doesn't count. */
    private static boolean isBusy() {
        for (Map.Entry<Thread, StackTraceElement[]> each : Thread.getAllStackTraces().entrySet()) {
            if (!each.getKey().getName().equals("Lodestar takes in code")) continue;
            boolean sleeps = false;
            for (StackTraceElement e : each.getValue()) if (e.getMethodName().startsWith("sleep")) sleeps = true;
            if (!sleeps) return true;
        }
        return false;
    }

    private static void until(String what, Callable<Boolean> isTrue) throws Exception {
        for (long end = System.nanoTime() + 20000000000L; !isTrue.call(); Thread.sleep(2)) if (System.nanoTime() > end) fail("Not yet: " + what);
    }

    /** What the Driver Station offers. */
    private String list() {
        synchronized (app.list) {
            TreeSet<String> all = new TreeSet<>(app.list.keySet());
            all.addAll(app.instances.keySet());
            all.remove("$Stop$Robot$");
            return all.toString();
        }
    }

    /** Presses INIT. Returns the first thing that the program says. */
    private String init(String program) throws Exception {
        app.said.clear();
        app.pressInit(program);
        until(program + " says something", () -> !app.said.isEmpty());
        return app.said.get(0);
    }

    private void start() throws Exception {
        app.start();
        until("the program runs", () -> !app.hasMoreToDo());
        Thread.sleep(5);
    }

    private void stop() throws Exception {
        app.pressStop();
        until("the program ends", () -> !app.hasMoreToDo() && app.active() == null && !isBusy());
    }

    private String runs(String program) throws Exception {
        String says = init(program);
        stop();
        return says;
    }

    // ---- The laptop -----------------------------------------------------------------------------------------------

    private static final class Source extends SimpleJavaFileObject {
        private final String text;

        Source(String name, String text) {
            super(URI.create("string:///" + (TEAM + name).replace('.', '/') + ".java"), Kind.SOURCE);
            this.text = "package org.firstinspires.ftc.teamcode; import com.qualcomm.robotcore.eventloop.opmode.*; "
                    + "import org.firstinspires.ftc.robotcore.internal.opmode.*; import io.github.rejatkrishnan.lodestar.ftc.PushedCodeTest; " + text;
        }

        @Override
        public CharSequence getCharContent(boolean ignoreEncodingErrors) {
            return text;
        }
    }

    private Map<String, byte[]> compile() throws IOException {
        JavaCompiler javac = ToolProvider.getSystemJavaCompiler();
        DiagnosticCollector<JavaFileObject> says = new DiagnosticCollector<>();
        Map<String, ByteArrayOutputStream> made = new LinkedHashMap<>();
        List<Source> sources = new ArrayList<>();
        code.forEach((name, text) -> sources.add(new Source(name, text)));
        try (StandardJavaFileManager files = javac.getStandardFileManager(says, null, null)) {
            JavaFileManager inMemory = new ForwardingJavaFileManager<JavaFileManager>(files) {
                @Override
                public JavaFileObject getJavaFileForOutput(Location location, String name, JavaFileObject.Kind kind, FileObject sibling) {
                    ByteArrayOutputStream out = new ByteArrayOutputStream();
                    made.put(name, out);
                    return new SimpleJavaFileObject(URI.create("mem:///" + name), kind) {
                        @Override
                        public ByteArrayOutputStream openOutputStream() {
                            return out;
                        }
                    };
                }
            };
            List<String> options = Arrays.asList("-proc:none", "-classpath", System.getProperty("java.class.path"));
            assertTrue(says.getDiagnostics().toString(), javac.getTask(null, inMemory, says, options, null, sources).call());
        }
        Map<String, byte[]> all = new LinkedHashMap<>();
        made.forEach((name, bytes) -> all.put(name, bytes.toByteArray()));
        return all;
    }

    /** What the laptop sends for the code as it is now. */
    private byte[] file(String parts) throws IOException {
        ByteArrayOutputStream file = new ByteArrayOutputStream();
        try (ZipOutputStream zip = new ZipOutputStream(file)) {
            StringBuilder list = new StringBuilder("format 1\nparts " + parts + "\ntime 2:32:10 PM\n");
            for (Map.Entry<String, byte[]> each : compile().entrySet()) {
                zip.putNextEntry(new ZipEntry(each.getKey().replace('.', '/') + ".class"));
                zip.write(each.getValue());
                if (!forTheApp.contains(each.getKey())) list.append("class ").append(each.getKey()).append('\n');
            }
            zip.putNextEntry(new ZipEntry(CodeFile.LIST));
            zip.write(list.toString().getBytes("UTF-8"));
        }
        return file.toByteArray();
    }

    /** Somebody at a laptop says this. */
    private String hears(byte[]... parts) throws IOException {
        ByteArrayOutputStream in = new ByteArrayOutputStream(), out = new ByteArrayOutputStream();
        for (byte[] each : parts) in.write(each);
        PushedCode.hear(app, new ByteArrayInputStream(in.toByteArray()), out);
        return out.toString("UTF-8");
    }

    private PushedCode.Answer push(byte[] file) throws IOException {
        String[] answer = hears((file.length + "\n").getBytes("UTF-8"), file).split("\n", 2);
        return new PushedCode.Answer(Integer.parseInt(answer[0]), answer[1]);
    }

    private PushedCode.Answer push() throws IOException {
        return push(file(app.parts));
    }

    /** Pushes, and expects that all goes well. */
    private String pushed() throws IOException {
        PushedCode.Answer answer = push();
        assertEquals(answer.text, PushedCode.IN, answer.code);
        return answer.text;
    }

    // ---- What has to happen ---------------------------------------------------------------------------------------

    @Test
    public void anEditIsOnTheRobotAtOnce() throws Exception {
        assertEquals("first", runs("Score RED"));
        assertNull(Lodestar.pushed());

        code.put("Numbers", "class Numbers { static String says() { return \"second\"; } }");
        app.said.clear();
        int before = app.listsSent;
        assertEquals("Your code is on the robot.", pushed());
        assertEquals("[New code is on the robot (2:32:10 PM).]", app.said.toString());
        assertEquals("2:32:10 PM", Lodestar.pushed());
        assertEquals(before + 1, app.listsSent);
        assertEquals("[Drive, Score RED, Some Library]", list());
        assertEquals("second", runs("Score RED"));
        assertEquals("from a library", runs("Some Library"));
        OpModeMeta score = app.list.get("Score RED").meta;
        assertEquals("AUTONOMOUS Match Drive ANDROID_STUDIO", score.flavor + " " + score.group + " " + score.autoTransition + " " + score.source);

        for (int i = 3; i < 8; i++) { // and again and again
            code.put("Numbers", "class Numbers { static String says() { return \"edit " + i + "\"; } }");
            pushed();
            assertEquals("edit " + i, runs("Score RED"));
        }
        // Android may still know a file with the same name, so none has the name of an older one.
        assertEquals("[code-6.jar, code.properties]", new TreeSet<>(Arrays.asList(app.folder.list())).toString());
        assertEquals("[]", app.warnings.toString());
        assertEquals("[]", app.errors.toString());
    }

    @Test
    public void programsComeAndGo() throws Exception {
        code.remove("Drive");
        code.put("Park", "@Autonomous(name = \"Park\") " + program("Park", "\"parks\""));
        code.put("Later", "@Disabled @TeleOp " + program("Later", "\"no\""));
        code.put("More", "public class More { @Utility(description = \"Looks\") public static " + program("Look", "\"looks\"").substring(7)
                + " @TeleOp(name = \" \") public static " + program("Nameless", "\"has the name of its class\"").substring(7) + " }");
        assertEquals("Your code is on the robot.\nNew on the Driver Station: \"Look\", \"Nameless\" and \"Park\".\nNot there any more: \"Drive\".", pushed());
        assertEquals("[Look, Nameless, Park, Score RED, Some Library]", list());
        assertEquals("parks", runs("Park"));
        assertEquals("looks", runs("Look"));
        assertEquals("has the name of its class", runs("Nameless"));
        assertEquals("UTILITY Looks", app.list.get("Look").meta.flavor + " " + app.list.get("Look").meta.description);

        code.remove("Park");
        assertEquals("Your code is on the robot.\nNot there any more: \"Park\".", pushed());
    }

    /** Tuning.java, for example, puts Lodestar's own programs on the list. They work with the team's newest Robot.java. */
    @Test
    public void theTeamsCodeCanPutProgramsOnTheListItself() throws Exception {
        String lists = "public class Lists { @OpModeRegistrar public static void all(%s manager) { ";
        code.put("Lists", String.format(lists, "OpModeManager") + "manager.register(\"Some Library\", PushedCodeTest.LibraryProgram.class); "
                + "manager.register(new OpModeMeta.Builder().setName(\"Made\").build(), new Made(\"one\")); } }");
        code.put("Made", "public class Made extends OpMode { private final String says; Made(String says) { this.says = says; } "
                + "public void init() { telemetry.addLine(says); } public void loop() {} }");
        assertEquals("Your code is on the robot.\nNew on the Driver Station: \"Made\".", pushed());
        assertEquals("[Drive, Made, Score RED, Some Library]", list());
        assertEquals("one", runs("Made"));

        code.put("Lists", String.format(lists, "AnnotatedOpModeManager") + "manager.register(\"Made\", new Made(\"two\")); manager.register(Drive.class); "
                + "manager.register(\"Second Drive\", Drive.class); } }");
        assertEquals("Your code is on the robot.\nNot there any more: \"Some Library\".", pushed()); // the code before has put it there
        assertEquals("[Drive, Made, Score RED]", list());
        assertEquals("two", runs("Made"));
        assertEquals("drives", runs("Drive"));

        restartRobot(); // the app puts its own programs on the list again
        code.put("Lists", String.format(lists, "OpModeManager") + "manager.register(\"Some Library\", new Made(\"three\")); } }");
        assertEquals("Your code is on the robot.\nNew on the Driver Station: \"Some Library-Made\".\nNot there any more: \"Made\".\n"
                + "There are two programs named \"Some Library\", so one is \"Some Library-Made\" now.", pushed());
        assertEquals("[Drive, Score RED, Some Library, Some Library-Made]", list());
        assertEquals("three", runs("Some Library-Made"));
        assertEquals("from a library", runs("Some Library"));
    }

    @Test
    public void aProgramThatRunsIsLeftAlone() throws Exception {
        code.put("Numbers", "class Numbers { static String says() { return \"second\"; } }");
        assertEquals("first", init("Score RED"));
        start();
        PushedCode.Answer answer = push();
        assertEquals("\"Score RED\" is running. Your code comes in as soon as it stops.", answer.text);
        assertEquals(PushedCode.LATER, answer.code);
        assertNull(Lodestar.pushed());
        assertNull(app.signOfOldCode);
        code.put("Numbers", "class Numbers { static String says() { return \"third\"; } }");
        assertEquals(PushedCode.LATER, push().code);
        stop();
        assertEquals("third", runs("Score RED"));
        assertEquals("[]", app.warnings.toString());
        assertEquals(2, app.folder.list().length);
    }

    @Test
    public void aPushDuringAProgramIsThereAfterThePowerWasOff() throws Exception {
        code.put("Numbers", "class Numbers { static String says() { return \"second\"; } }");
        init("Score RED");
        start();
        assertEquals(PushedCode.LATER, push().code);
        PushedCode.startOver(); // somebody switches the robot off
        stop();
        restartRobot();
        assertEquals("second", runs("Score RED"));
        assertEquals("[]", app.warnings.toString());
    }

    @Test
    public void codeThatDoesNotWorkChangesNothing() throws Exception {
        code.put("Numbers", "class Numbers { static String says() { return \"second\"; } }");
        pushed();
        code.put("Numbers", "class Numbers { static String says() { return \"third\"; } }");
        app.canExchange = false;
        String why = "The robot can't use this code (java.lang.IllegalStateException: There is no list), so it keeps the code that it had.";
        PushedCode.Answer answer = push();
        assertEquals(why, answer.text);
        assertEquals(PushedCode.BROKEN, answer.code);
        assertEquals("second", runs("Score RED"));

        // Nobody sits at the laptop any more when a program ends, so the Driver Station has to say it.
        init("Score RED");
        start();
        assertEquals(PushedCode.LATER, push().code);
        assertEquals("[]", app.warnings.toString());
        stop();
        assertEquals("[" + why + "]", app.warnings.toString());

        app.canExchange = true;
        switchOn();
        assertEquals("second", runs("Score RED"));
    }

    @Test
    public void aProgramThatWaitsForStartSaysThatItIsOld() throws Exception {
        code.put("Numbers", "class Numbers { static String says() { return \"second\"; } }");
        assertEquals("first", init("Score RED"));
        String old = "\"Score RED\" still has the code from before your push. Press STOP, then INIT.";
        assertEquals("Your code is on the robot.\n" + old, pushed());
        assertEquals(old, app.signOfOldCode);
        start();
        assertEquals(old, app.signOfOldCode);
        stop();
        assertNull(app.signOfOldCode);
        assertEquals("second", runs("Score RED"));
    }

    @Test
    public void theCodeStaysUntilTheNextInstallation() throws Exception {
        code.put("Numbers", "class Numbers { static String says() { return \"second\"; } }");
        code.put("Park", "@Autonomous " + program("Park", "\"parks\""));
        pushed();
        restartRobot();
        assertEquals("[Drive, Park, Score RED, Some Library]", list());
        assertEquals("second", runs("Score RED"));

        for (int i = 0; i < 2; i++) {
            switchOn();
            assertEquals("[Drive, Park, Score RED, Some Library]", list());
            assertEquals("second", runs("Score RED"));
            assertEquals("2:32:10 PM", Lodestar.pushed());
        }
        code.put("Numbers", "class Numbers { static String says() { return \"installed\"; } }");
        install("Tuesday");
        assertEquals("[Drive, Score RED, Some Library]", list());
        assertEquals("installed", runs("Score RED"));
        assertNull(Lodestar.pushed());
        assertEquals("only the note", 1, app.folder.list().length);
        assertEquals("[]", app.warnings.toString());
        code.put("Numbers", "class Numbers { static String says() { return \"last\"; } }");
        pushed();
        assertEquals("last", runs("Score RED"));
    }

    @Test
    public void codeThatEndsTheAppIsNotTakenInForever() throws Exception {
        code.put("Numbers", "class Numbers { static String says() { return \"second\"; } }");
        pushed();
        PushedCode.proven = 100000;
        for (int i = 0; i < 3; i++) {
            switchOn();
            assertEquals("second", runs("Score RED"));
            assertEquals("[]", app.warnings.toString());
        }
        switchOn(); // it has never lived long enough
        assertEquals("first", runs("Score RED"));
        assertEquals("[The app has ended 3 times right after it took in the code from your last push, so the robot has the code from the last \"Run\" in "
                + "Android Studio. Push again.]", app.warnings.toString());
        app.warnings.clear();

        PushedCode.proven = 1;
        pushed();
        for (int i = 0; i < 6; i++) {
            switchOn();
            assertEquals("second", runs("Score RED"));
            until("it has proven itself", () -> new String(BlocksRobot.read(new File(app.folder, "code.properties")), "UTF-8").contains("starts=0"));
        }
        assertEquals("[]", app.warnings.toString());
    }

    @Test
    public void onlyFitsIntoAnAppWithTheSameLibraries() throws Exception {
        byte[] sent = file("FIRST 13, Lodestar 1");
        PushedCode.Answer answer = push(sent);
        assertEquals("The app on the robot has other libraries, settings or sensor drivers than your project.", answer.text);
        assertEquals(PushedCode.NEEDS_THE_APP, answer.code);
        app.parts = null; // nobody has written anything into it
        assertEquals(PushedCode.NEEDS_THE_APP, push(sent).code);
        assertEquals("first", runs("Score RED"));
        String files = Arrays.toString(app.folder.list());
        assertFalse(files, files.contains("code-"));
    }

    /** The laptop asks first, and installs the whole app at once if that doesn't fit. */
    @Test
    public void saysWhichAppIsThere() throws Exception {
        assertEquals("5\n" + app.parts, hears("0\n".getBytes("UTF-8")));
    }

    @Test
    public void whatDoesNotArriveIsNotUsed() throws Exception {
        byte[] sent = file(app.parts);
        assertEquals("", hears((sent.length + "\n").getBytes("UTF-8"), Arrays.copyOf(sent, sent.length - 1)));
        assertEquals("", hears("something far too long for a number\n".getBytes("UTF-8")));
        assertEquals("", hears("12".getBytes("UTF-8")));
        assertEquals("4\nThe robot could not take in your code: java.lang.NumberFormatException: For input string: \"what\"", hears("what\n".getBytes("UTF-8")));
        assertEquals("first", runs("Score RED"));

        byte[] damaged = sent.clone();
        Arrays.fill(damaged, damaged.length - 60, damaged.length, (byte) 7);
        assertEquals(PushedCode.BROKEN, push(damaged).code);
        assertEquals("first", runs("Score RED"));
        pushed();
    }

    /** The configuration of the robot knows the app's class of a driver, so the program has to ask for that one, too. */
    @Test
    public void driversComeFromTheApp() throws Exception {
        code.put("Sensor", "public class Sensor { public static String says() { return \"old driver\"; } }");
        install("Tuesday");
        code.put("Sensor", "public class Sensor { public static String says() { return \"new driver\"; } }");
        code.put("Numbers", "class Numbers { static String says() { return Sensor.says(); } }");
        forTheApp.add(TEAM + "Sensor");
        pushed();
        assertEquals("old driver", runs("Score RED"));
    }

    /** Pedro Pathing 3 brings a library along that reloads code, too. Both together would put every program on the list twice. */
    @Test
    public void goesThroughSlothIfThatIsInTheApp() throws Exception {
        app.sloth = new File(hub.getRoot(), "dairy/sloth");
        assertEquals("Your code is on the robot. Sloth has taken it in, a library that is also in your project.", pushed());
        assertEquals("2:32:10 PM", Lodestar.pushed());
        assertEquals("[lodestar-1.jar]", Arrays.toString(app.sloth.list()));
        assertEquals("first", runs("Score RED")); // Sloth's part doesn't happen here
        switchOn();
        assertNull("this is Sloth's part, too", Lodestar.pushed());

        PushedCode.slothsTime = 100;
        app.slothWorks = false;
        PushedCode.Answer answer = push();
        assertEquals("Sloth, a library that is also in your project, does not take in your code. Use \"Run\" in Android Studio.", answer.text);
        assertEquals(PushedCode.BROKEN, answer.code);
    }

    @Test
    public void slothWaitsForTheEndOfAProgram() throws Exception {
        app.sloth = new File(hub.getRoot(), "dairy/sloth");
        assertEquals("first", init("Score RED"));
        PushedCode.Answer answer = push();
        assertEquals("\"Score RED\" is still on. Your code comes in as soon as somebody presses STOP.", answer.text);
        assertEquals(PushedCode.LATER, answer.code);
        assertEquals("[lodestar-1.jar]", Arrays.toString(app.sloth.list()));
    }

    @Test
    public void mistakesInOneClassLeaveTheOthersAlone() throws Exception {
        code.put("Hidden", "@TeleOp " + program("Hidden", "\"no\"").substring(7));
        code.put("Nothing", "@TeleOp public class Nothing {}");
        code.put("Outside", "public class Outside { @TeleOp public " + program("Inside", "\"no\"").substring(7) + " }");
        code.put("Lists", "public class Lists { @OpModeRegistrar public static void all(OpModeManager manager) { throw new IllegalStateException(\"Oh\"); } }");
        code.put("Twice", "@TeleOp(name = \"Drive\") " + program("Twice", "\"the other one\""));
        code.put("Strange", "@TeleOp(name = \"$Stop$Robot$\") " + program("Strange", "\"no\""));
        String[] says = pushed().split("\n");
        assertEquals("[\"$Stop$Robot$\" can't be the name of a program., Hidden can't be a program, because the class is not public., "
                + "Inside can't be a program, because the class is inside of another class and not static., New on the Driver Station: \"Drive-Twice\"., "
                + "Nothing can't be a program, because the class does not extend OpMode., "
                + "There are two programs named \"Drive\", so one is \"Drive-Twice\" now., Your code is on the robot., "
                + "org.firstinspires.ftc.teamcode.Lists.all has ended with an error: java.lang.IllegalStateException: Oh]",
                new TreeSet<>(Arrays.asList(says)).toString());
        assertEquals("drives", runs("Drive"));
        assertEquals("the other one", runs("Drive-Twice"));
        assertEquals("first", runs("Score RED"));
    }
}
