package io.github.rejatkrishnan.lodestar.simulator;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.ftc.LodestarOpMode;
import io.github.rejatkrishnan.lodestar.hardware.CodeFolder;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.IOException;
import java.io.OutputStream;
import java.lang.reflect.Modifier;
import java.net.URI;
import java.nio.charset.StandardCharsets;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Deque;
import java.util.HashMap;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.TreeMap;
import java.util.regex.Pattern;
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
final class RobotCode extends CodeFolder {
    /** So many mistakes are kept for each compilation. One for each file is shown. */
    private static final String MOST_MISTAKES = "9999";

    private Map<String, String> compiled = Collections.emptyMap(); // the files that were compiled, each with its time and length
    private boolean loaded;

    private volatile Classes classes = new Classes(); // those in use
    private volatile Map<String, Class<? extends OpMode>> opModes = Collections.emptyMap();
    private volatile Map<String, String> leftOut = Collections.emptyMap();
    private volatile List<String> mistakes = Collections.emptyList();

    /** @param folder TeamCode's src/main/java */
    RobotCode(File folder) {
        super(folder);
    }

    /** Every OpMode that drives a Lodestar robot, by its name. Those that are disabled on the robot are in here too. */
    Map<String, Class<? extends OpMode>> opModes() {
        return opModes;
    }

    /** The robot of an OpMode that a team has written in its own way, or null if it has none. */
    Class<? extends LodestarRobot> robotOf(Class<?> opMode) {
        return classes.robotOf(opMode.getName());
    }

    /** The files that are not in the simulator, each with the reason, such as "Lights.java, line 3: package x does not exist". */
    List<String> leftOut() {
        return new ArrayList<>(leftOut.values());
    }

    /** What is wrong with the changed files, in the same words. As long as there is something, the code from before stays in use. */
    @Override
    public List<String> mistakes() {
        return mistakes;
    }

    @Override
    public synchronized String write(String file, String before, String after) {
        compiled = Collections.emptyMap(); // the file's time and length could still be the same
        return super.write(file, before, after);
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
        this.classes = classes;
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
        for (String file : files) sources.add(new Source(file));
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

        Source(String file) throws IOException {
            super(new File(folder, file).toURI(), Kind.SOURCE);
            this.file = file;
            words = read(file);
            if (words == null) throw new IOException("There is no file " + file + " any more.");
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

        Map<String, Class<? extends OpMode>> opModes() {
            Map<String, Class<? extends OpMode>> all = new TreeMap<>();
            for (String name : made.keySet()) {
                try {
                    Class<?> c = loadClass(name);
                    Autonomous auto = c.getAnnotation(Autonomous.class);
                    TeleOp teleOp = c.getAnnotation(TeleOp.class);
                    if (!OpMode.class.isAssignableFrom(c) || auto == null && teleOp == null) continue;
                    if (!LodestarOpMode.class.isAssignableFrom(c) && robotOf(name) == null) continue;
                    String shown = auto != null ? auto.name() : teleOp.name();
                    all.put(shown.isEmpty() ? c.getSimpleName() : shown, c.asSubclass(OpMode.class));
                } catch (ClassNotFoundException | LinkageError e) {
                    // It needs something only a robot has.
                }
            }
            return all;
        }

        /** Looks in the class itself first, then in all classes whose names are in it, then in those whose names are in them, and so on. */
        Class<? extends LodestarRobot> robotOf(String opMode) {
            Set<String> seen = new HashSet<>();
            Deque<String> next = new ArrayDeque<>();
            for (String name = opMode; name != null; name = next.poll()) {
                if (!seen.add(name)) continue;
                try {
                    Class<?> c = loadClass(name);
                    boolean isRobot = LodestarRobot.class.isAssignableFrom(c) && !Modifier.isAbstract(c.getModifiers());
                    if (isRobot) return c.asSubclass(LodestarRobot.class);
                } catch (ClassNotFoundException | LinkageError e) {
                    continue;
                }
                String text = new String(made.get(name).toByteArray(), StandardCharsets.ISO_8859_1);
                for (String other : made.keySet()) {
                    if (Pattern.compile(Pattern.quote(other.replace('.', '/')) + "(?![\\w$])").matcher(text).find()) next.add(other);
                }
            }
            return null;
        }
    }
}
