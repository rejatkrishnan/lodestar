package io.github.rejatkrishnan.lodestar.ftc;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assume.assumeTrue;

import io.github.rejatkrishnan.lodestar.LodestarRobot;
import java.io.DataInputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.lang.reflect.Array;
import java.lang.reflect.Method;
import java.lang.reflect.Modifier;
import java.security.CodeSource;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import org.junit.Test;

/** A Control Hub runs Android 7.1. FIRST's own page translates the library for it, when a team uploads it for OnBot Java or FTC Blocks. */
public class OldAndroidTest {
    /**
     * FIRST's page translates for every Android there ever was. The oldest ones had no static methods in interfaces, so it looks for
     * something like {@code Comparator.naturalOrder()} in a class "Comparator$-CC", which no Control Hub has. Android Studio doesn't do
     * that, so nothing else would show it.
     */
    @Test
    public void usesNoStaticMethodsOfJavasInterfaces() throws Exception {
        CodeSource from = LodestarRobot.class.getProtectionDomain() == null ? null : LodestarRobot.class.getProtectionDomain().getCodeSource();
        assumeTrue("Android keeps no class files", from != null);
        List<File> files = new ArrayList<>();
        collect(new File(from.getLocation().toURI()), files);
        assertTrue("only " + files.size() + " class files", files.size() > 150);

        List<String> wrong = new ArrayList<>();
        for (File each : files) {
            if (each.getName().contains("Test")) continue; // not a part of the library
            for (String call : staticCalls(each)) wrong.add(each.getName() + " calls " + call);
        }
        assertEquals(Collections.emptyList(), wrong);
    }

    /** One that does it, so that the test above can't pass by mistake. */
    private static final class Example {
        final List<String> names = new ArrayList<>(Arrays.asList("b", "a"));

        void sort() {
            names.sort(Comparator.naturalOrder());
        }
    }

    @Test
    public void wouldNoticeThem() throws Exception {
        CodeSource from = Example.class.getProtectionDomain() == null ? null : Example.class.getProtectionDomain().getCodeSource();
        assumeTrue("Android keeps no class files", from != null);
        Example example = new Example();
        example.sort();
        assertEquals("a", example.names.get(0));
        File its = new File(new File(from.getLocation().toURI()), Example.class.getName().replace('.', '/') + ".class");
        assertEquals(Collections.singletonList("java.util.Comparator.naturalOrder"), staticCalls(its));
    }

    private static void collect(File from, List<File> files) {
        File[] inside = from.listFiles();
        if (inside == null) {
            if (from.getName().endsWith(".class")) files.add(from);
            return;
        }
        for (File each : inside) collect(each, files);
    }

    private static List<String> staticCalls(File file) throws Exception {
        List<String> all = new ArrayList<>();
        for (String[] call : callsOfInterfaces(file)) {
            if (call[0].startsWith("java.") && isStatic(Class.forName(call[0]), call[1], call[2])) all.add(call[0] + "." + call[1]);
        }
        return all;
    }

    private static boolean isStatic(Class<?> type, String name, String types) {
        for (Method each : type.getDeclaredMethods()) {
            if (each.getName().equals(name) && Modifier.isStatic(each.getModifiers())
                    && types.startsWith("(" + letters(each.getParameterTypes()) + ")")) {
                return true;
            }
        }
        return false;
    }

    /** What a class file writes for some types. */
    private static String letters(Class<?>[] types) {
        StringBuilder all = new StringBuilder();
        for (Class<?> each : types) {
            String of = Array.newInstance(each, 0).getClass().getName(); // "[Ljava.lang.String;" or "[D"
            all.append(of.substring(1).replace('.', '/'));
        }
        return all.toString();
    }

    /** All calls of interfaces that a class file names: the interface, the method and its types. */
    private static List<String[]> callsOfInterfaces(File file) throws IOException {
        try (DataInputStream in = new DataInputStream(new FileInputStream(file))) {
            in.readFully(new byte[8]);
            int count = in.readUnsignedShort();
            Object[] all = new Object[count];
            for (int i = 1; i < count; i++) {
                int kind = in.readUnsignedByte();
                switch (kind) {
                    case 1: all[i] = in.readUTF(); break;                                                    // some text
                    case 3: case 4: in.readInt(); break;                                                     // a number
                    case 5: case 6: in.readLong(); i++; break;                                               // one that takes two places
                    case 7: case 8: case 16: case 19: case 20: all[i] = in.readUnsignedShort(); break;       // the place of its name
                    case 15: in.readUnsignedByte(); in.readUnsignedShort(); break;
                    default: all[i] = new int[] {kind, in.readUnsignedShort(), in.readUnsignedShort()};
                }
            }
            List<String[]> calls = new ArrayList<>();
            for (Object each : all) {
                if (!(each instanceof int[]) || ((int[]) each)[0] != 11) continue; // 11 is a method of an interface
                int[] call = (int[]) each, name = (int[]) all[call[2]];
                String type = (String) all[(Integer) all[call[1]]];
                calls.add(new String[] {type.replace('/', '.'), (String) all[name[1]], (String) all[name[2]]});
            }
            return calls;
        }
    }
}
