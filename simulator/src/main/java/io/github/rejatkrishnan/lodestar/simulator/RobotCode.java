package io.github.rejatkrishnan.lodestar.simulator;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import io.github.rejatkrishnan.lodestar.ftc.LodestarOpMode;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.IOException;
import java.io.OutputStream;
import java.net.URI;
import java.nio.ByteBuffer;
import java.nio.charset.CharacterCodingException;
import java.nio.charset.Charset;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;
import javax.tools.Diagnostic;
import javax.tools.DiagnosticCollector;
import javax.tools.FileObject;
import javax.tools.ForwardingJavaFileManager;
import javax.tools.JavaCompiler;
import javax.tools.JavaFileManager;
import javax.tools.JavaFileObject;
import javax.tools.SimpleJavaFileObject;
import javax.tools.StandardJavaFileManager;
import javax.tools.ToolProvider;

/**
 * The code in TeamCode, compiled for this computer. After a change it is compiled again, so nobody has to start the simulator again to
 * try something.
 */
final class RobotCode {
    /** So many mistakes are kept for each compilation. One for each file is shown. */
    private static final String MOST_MISTAKES = "9999";

    private final File folder;
    private Map<String, String> compiled = Collections.emptyMap(); // the files that were compiled, each with its time and length
    private boolean loaded;

    private volatile Map<String, Class<? extends LodestarOpMode>> opModes = Collections.emptyMap();
    private volatile Map<String, String> leftOut = Collections.emptyMap();
    private volatile List<String> mistakes = Collections.emptyList();

    /** @param folder TeamCode's src/main/java */
    RobotCode(File folder) {
        this.folder = folder;
    }

    /** Every OpMode made with Lodestar, by its name. Those that are disabled on the robot are in here too. */
    Map<String, Class<? extends LodestarOpMode>> opModes() {
        return opModes;
    }

    /** The files that are not in the simulator, each with the reason, such as "Lights.java, line 3: package x does not exist". */
    List<String> leftOut() {
        return new ArrayList<>(leftOut.values());
    }

    /** What is wrong with the changed files, in the same words. As long as there is something, the code from before stays in use. */
    List<String> mistakes() {
        return mistakes;
    }

    // ---- The files -----------------------------------------------------------------------------------------

    /** Every Java file in the folder, by its place in there, such as "autos/ClosedSideAuto.java". */
    List<String> files() {
        List<String> all = new ArrayList<>();
        list(folder, "", all);
        Collections.sort(all);
        return all;
    }

    private static void list(File folder, String inFolder, List<String> all) {
        File[] files = folder.listFiles();
        if (files == null) return;
        for (File f : files) {
            if (f.isDirectory()) list(f, inFolder + f.getName() + "/", all);
            else if (f.getName().endsWith(".java")) all.add(inFolder + f.getName());
        }
    }

    /** What is in a file, or null if there is none. */
    String read(String file) {
        try {
            return files().contains(file) ? new Text(file).words : null;
        } catch (IOException e) {
            return null;
        }
    }

    /** Changes a file, but only if it still is as it was. Returns why it did not work, or null. */
    synchronized String write(String file, String before, String after) {
        String name = nameOf(file);
        if (after == null || !files().contains(file)) return "There is no file " + name + " any more.";
        try {
            Text t = new Text(file);
            if (!t.words.equals(before)) return name + " was changed somewhere else. Open it again.";
            String all = t.windows ? after.replace("\n", "\r\n") : after;
            if (!t.letters.newEncoder().canEncode(all)) return name + " cannot hold all of these letters. Copy the code instead.";
            Files.write(new File(folder, file).toPath(), all.getBytes(t.letters));
            compiled = Collections.emptyMap(); // its time and length could still be the same
            return null;
        } catch (IOException e) {
            return name + " could not be saved: " + e.getMessage();
        }
    }

    private static String nameOf(String file) {
        return file.substring(file.lastIndexOf('/') + 1);
    }

    /** A file as it is right now. */
    private final class Text {
        final Charset letters;
        final boolean windows; // lines end as Windows likes it
        final String words;

        Text(String file) throws IOException {
            byte[] bytes = Files.readAllBytes(new File(folder, file).toPath());
            Charset how = StandardCharsets.UTF_8;
            String all;
            try {
                all = how.newDecoder().decode(ByteBuffer.wrap(bytes)).toString();
            } catch (CharacterCodingException e) { // an old file. This way every letter stays as it is.
                how = StandardCharsets.ISO_8859_1;
                all = new String(bytes, how);
            }
            letters = how;
            windows = all.contains("\r\n");
            words = all.replace("\r\n", "\n");
        }
    }

    // ---- Compiling -----------------------------------------------------------------------------------------

    /**
     * Compiles the code if a file has changed since the last time. The first time, files with mistakes and files that need something
     * only a robot has are left out, so that the rest runs. Later, a new mistake keeps the code from before in use.
     *
     * @return whether the OpModes are new ones now
     */
    synchronized boolean refresh() throws IOException {
        List<String> rest = files();
        Map<String, String> now = new HashMap<>();
        for (String file : rest) {
            File f = new File(folder, file);
            now.put(file, f.lastModified() + " " + f.length());
        }
        if (now.equals(compiled)) return false;
        compiled = now;
        Map<String, String> without = new LinkedHashMap<>();
        Classes classes = new Classes();
        for (Map<String, String> wrong = compile(rest, classes); !wrong.isEmpty(); wrong = compile(rest, classes)) {
            Map<String, String> fresh = new LinkedHashMap<>(wrong);
            fresh.keySet().removeAll(leftOut.keySet());
            if (loaded && !fresh.isEmpty()) {
                mistakes = new ArrayList<>(fresh.values());
                return false;
            }
            without.putAll(wrong);
            rest.removeAll(wrong.keySet());
            classes = new Classes();
        }
        opModes = classes.opModes();
        leftOut = without;
        mistakes = Collections.emptyList();
        return loaded = true;
    }

    /** Returns the files with mistakes, each with the first one in it. */
    private Map<String, String> compile(List<String> files, Classes into) throws IOException {
        JavaCompiler compiler = ToolProvider.getSystemJavaCompiler();
        if (compiler == null) throw new IllegalStateException("This Java cannot compile. Use the one that comes with Android Studio.");
        List<Source> sources = new ArrayList<>();
        for (String file : files) sources.add(new Source(file, new Text(file).words));
        DiagnosticCollector<JavaFileObject> messages = new DiagnosticCollector<>();
        try (StandardJavaFileManager disk = compiler.getStandardFileManager(messages, null, StandardCharsets.UTF_8);
             JavaFileManager manager = new Memory(disk, into)) {
            List<String> options = Arrays.asList("-classpath", System.getProperty("java.class.path"), "-g", "-nowarn", "-proc:none",
                    "-Xmaxerrs", MOST_MISTAKES);
            if (compiler.getTask(null, manager, messages, options, null, sources).call()) return Collections.emptyMap();
        }
        Map<String, String> wrong = new LinkedHashMap<>();
        for (Diagnostic<? extends JavaFileObject> d : messages.getDiagnostics()) {
            if (d.getKind() != Diagnostic.Kind.ERROR || !(d.getSource() instanceof Source)) continue;
            String file = ((Source) d.getSource()).file, why = d.getMessage(Locale.ENGLISH).trim().replaceAll("\\s*\\n\\s*", ", ");
            if (!wrong.containsKey(file)) wrong.put(file, nameOf(file) + ", line " + d.getLineNumber() + ": " + why.replaceAll(" +", " "));
        }
        if (wrong.isEmpty()) throw new IllegalStateException("The robot's code could not be compiled: " + messages.getDiagnostics());
        return wrong;
    }

    private final class Source extends SimpleJavaFileObject {
        final String file;
        private final String words;

        Source(String file, String words) {
            super(new File(folder, file).toURI(), Kind.SOURCE);
            this.file = file;
            this.words = words;
        }

        @Override
        public CharSequence getCharContent(boolean ignoreEncodingErrors) {
            return words;
        }
    }

    /** Lets the compiler put what it makes into the memory. */
    private static final class Memory extends ForwardingJavaFileManager<StandardJavaFileManager> {
        private final Classes classes;

        Memory(StandardJavaFileManager disk, Classes classes) {
            super(disk);
            this.classes = classes;
        }

        @Override
        public JavaFileObject getJavaFileForOutput(Location where, String name, JavaFileObject.Kind kind, FileObject from) {
            ByteArrayOutputStream bytes = new ByteArrayOutputStream();
            classes.made.put(name, bytes);
            return new SimpleJavaFileObject(URI.create("memory:///" + name.replace('.', '/') + kind.extension), kind) {
                @Override
                public OutputStream openOutputStream() {
                    return bytes;
                }
            };
        }
    }

    /** One compilation. The next one gets another of these, which knows nothing of this one. */
    private static final class Classes extends ClassLoader {
        final Map<String, ByteArrayOutputStream> made = new TreeMap<>();

        Classes() {
            super(RobotCode.class.getClassLoader());
        }

        @Override
        protected Class<?> findClass(String name) throws ClassNotFoundException {
            ByteArrayOutputStream bytes = made.get(name);
            if (bytes == null) throw new ClassNotFoundException(name);
            return defineClass(name, bytes.toByteArray(), 0, bytes.size());
        }

        Map<String, Class<? extends LodestarOpMode>> opModes() {
            Map<String, Class<? extends LodestarOpMode>> all = new TreeMap<>();
            for (String name : made.keySet()) {
                try {
                    Class<?> c = loadClass(name);
                    Autonomous auto = c.getAnnotation(Autonomous.class);
                    TeleOp teleOp = c.getAnnotation(TeleOp.class);
                    if (!LodestarOpMode.class.isAssignableFrom(c) || auto == null && teleOp == null) continue;
                    String shown = auto != null ? auto.name() : teleOp.name();
                    all.put(shown.isEmpty() ? c.getSimpleName() : shown, c.asSubclass(LodestarOpMode.class));
                } catch (ClassNotFoundException | LinkageError e) {
                    // It needs something only a robot has.
                }
            }
            return all;
        }
    }
}
