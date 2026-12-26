package io.github.rejatkrishnan.lodestar.hardware;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.nio.charset.Charset;
import java.nio.charset.StandardCharsets;
import java.util.Arrays;
import java.util.Collections;
import org.junit.Before;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

/** The path maker changes a team's own files. Nothing else in them may change, and nobody's work may get lost. */
public class CodeFolderTest {
    @Rule
    public final TemporaryFolder disk = new TemporaryFolder();

    private File folder;
    private CodeFolder code;

    @Before
    public void make() throws IOException {
        folder = disk.newFolder("java");
        code = new CodeFolder(folder);
    }

    private void put(String file, String text, Charset letters) throws IOException {
        File to = new File(folder, file);
        assertTrue(to.getParentFile().isDirectory() || to.getParentFile().mkdirs());
        try (FileOutputStream out = new FileOutputStream(to)) {
            out.write(text.getBytes(letters));
        }
    }

    private void isOnDisk(String file, String text, Charset letters) throws IOException {
        assertArrayEquals(text.getBytes(letters), CodeFolder.bytes(new File(folder, file)));
    }

    @Test
    public void findsTheJavaFiles() throws IOException {
        assertEquals(Collections.<String>emptyList(), code.files());
        put("team/autos/Right.java", "", StandardCharsets.UTF_8);
        put("team/Robot.java", "", StandardCharsets.UTF_8);
        put("team/Robot.java.new", "", StandardCharsets.UTF_8);
        put("team/readme.md", "", StandardCharsets.UTF_8);
        assertEquals(Arrays.asList("team/Robot.java", "team/autos/Right.java"), code.files());
        assertEquals(Collections.<String>emptyList(), new CodeFolder(new File(folder, "none")).files());
    }

    @Test
    public void keepsLineEndsAndLetters() throws IOException {
        put("A.java", "int a;\r\n// \u00e4 \u20ac\r\n", StandardCharsets.UTF_8);
        String before = code.read("A.java");
        assertEquals("int a;\n// \u00e4 \u20ac\n", before);
        assertNull(code.write("A.java", before, before.replace("int a;", "int a;\nint b;")));
        isOnDisk("A.java", "int a;\r\nint b;\r\n// \u00e4 \u20ac\r\n", StandardCharsets.UTF_8);

        put("Old.java", "int a; // \u00e4\n", StandardCharsets.ISO_8859_1);
        assertNull(code.write("Old.java", code.read("Old.java"), "int b; // \u00e4\n"));
        isOnDisk("Old.java", "int b; // \u00e4\n", StandardCharsets.ISO_8859_1);
        assertEquals("Old.java cannot hold all of these letters. Copy the code instead.",
                code.write("Old.java", "int b; // \u00e4\n", "int b; // \u20ac\n"));
        isOnDisk("Old.java", "int b; // \u00e4\n", StandardCharsets.ISO_8859_1);
    }

    @Test
    public void losesNobodysWork() throws IOException {
        put("team/Robot.java", "int a;", StandardCharsets.UTF_8);
        String before = code.read("team/Robot.java");
        put("team/Robot.java", "int theirs;", StandardCharsets.UTF_8);
        assertEquals("Robot.java was changed somewhere else. Open it again.", code.write("team/Robot.java", before, "int mine;"));
        isOnDisk("team/Robot.java", "int theirs;", StandardCharsets.UTF_8);
        assertEquals("Robot.java was changed somewhere else. Open it again.", code.write("team/Robot.java", null, "int mine;"));
    }

    @Test
    public void staysInItsFolder() throws IOException {
        File outside = disk.newFile("Outside.java");
        assertNull(code.read("../Outside.java"));
        assertEquals("There is no file Outside.java any more.", code.write("../Outside.java", "", "x"));
        assertEquals("There is no file New.java any more.", code.write("New.java", "", "x"));
        assertEquals(0, outside.length());
    }
}
