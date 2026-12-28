package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Collectors;
import java.util.stream.Stream;
import org.junit.Test;

/**
 * Android 7.1, which a Control Hub runs, never translates a method into quick code if it finds a line in it that would fail for sure. For that, it is
 * enough that an array begins as null and that the same method reads from it, even if it checks for null first. Such a method then takes 30 to 100
 * times as long as others, and nothing says so.
 */
public class QuickOnAndroidTest {
    private static final Pattern ARRAYS = Pattern.compile("\\w(?:\\[])+ (\\w+ = [^;]*);"), ITS_NAME = Pattern.compile("(?:^|, )(\\w+) = ");

    @Test
    public void noArrayBeginsAsNull() throws IOException {
        Path sources = Paths.get("src/main/java");
        if (!Files.exists(sources)) sources = Paths.get("lodestar/src/main/java");
        List<Path> files;
        try (Stream<Path> all = Files.walk(sources)) {
            files = all.filter(f -> f.toString().endsWith(".java")).collect(Collectors.toList());
        }
        assertTrue(files.size() > 100);
        List<String> found = new ArrayList<>();
        for (Path file : files) {
            for (String name : beginAsNull(new String(Files.readAllBytes(file), StandardCharsets.UTF_8))) found.add(file.getFileName() + ": " + name);
        }
        assertEquals("Let it begin with something else, or remember its number instead", new ArrayList<String>(), found);
    }

    @Test
    public void findsThem() {
        assertEquals("[best]", in("double[] best = null; for (double[] x : all) if (best == null || x[0] < best[0]) best = x;"));
        assertEquals("[place]", in("double[] place = null, height = null; if (place != null) use(height, place[0]);"));
        assertEquals("[last]", in("int[] last = hits.isEmpty() ? null : hits.get(0); if (last != null) last[1] = 5;"));
        assertEquals("[files]", in("File[] files = folder != null ? folder.listFiles() : null; if (files != null) for (File f : files) use(f);"));
        assertEquals("[row]", in("double[][] row = null; if (row != null) use(row.length);"));
        assertEquals("[]", in("double[] best = null; for (double[] x : all) if (best == null || off(x) < off(best)) best = x; return best;"));
        assertEquals("[]", in("double[] best = all.get(0); for (double[] x : all) if (x != null && x[0] < best[0]) best = x;"));
        assertEquals("[]", in("{ double[] x = null; use(x); } { use(x[0]); }"));
    }

    private static String in(String code) {
        return beginAsNull("class A { void a() { " + code + " } }").toString();
    }

    /** The names of all arrays that begin as null, or perhaps as null, and that the same block reads from. */
    private static List<String> beginAsNull(String code) {
        List<String> names = new ArrayList<>();
        for (Matcher arrays = ARRAYS.matcher(code); arrays.find(); ) {
            String all = arrays.group(1), block = restOfBlock(code, arrays.end());
            Matcher name = ITS_NAME.matcher(all);
            for (boolean more = name.find(); more; ) {
                String its = name.group(1);
                int from = name.end();
                more = name.find();
                String value = all.substring(from, more ? name.start() : all.length()).trim();
                if (!value.equals("null") && !value.contains("? null :") && !value.endsWith(": null")) continue;
                if (Pattern.compile("\\b" + its + "(\\[|\\.length\\b|\\.clone\\()|: " + its + "\\)").matcher(block).find()) names.add(its);
            }
        }
        return names;
    }

    private static String restOfBlock(String code, int from) {
        int deep = 0;
        for (int i = from; i < code.length(); i++) {
            char c = code.charAt(i);
            if (c == '{') deep++;
            else if (c == '}' && --deep < 0) return code.substring(from, i);
        }
        return code.substring(from);
    }
}
