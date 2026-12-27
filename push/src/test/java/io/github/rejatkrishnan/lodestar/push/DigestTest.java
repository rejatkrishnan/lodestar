package io.github.rejatkrishnan.lodestar.push;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.zip.ZipEntry;
import java.util.zip.ZipOutputStream;
import javax.tools.ToolProvider;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

/** The text that stands for everything in an app that a push doesn't exchange. */
public class DigestTest {
    @Rule
    public final TemporaryFolder laptop = new TemporaryFolder();

    /** @param all names and contents in turn */
    private File library(String name, long time, String... all) throws IOException {
        File file = new File(laptop.getRoot(), name);
        try (ZipOutputStream zip = new ZipOutputStream(Files.newOutputStream(file.toPath()))) {
            for (int i = 0; i < all.length; i += 2) {
                ZipEntry each = new ZipEntry(all[i]);
                each.setTime(time);
                zip.putNextEntry(each);
                zip.write(all[i + 1].getBytes(StandardCharsets.UTF_8));
            }
        }
        return file;
    }

    private static String text(File... libraries) throws IOException {
        Digest digest = new Digest();
        for (File each : libraries) digest.addClasses(each);
        return digest.text();
    }

    @Test
    public void onlyChangesWithTheContents() throws IOException {
        File one = library("one.jar", 1700000000000L, "com/a/A.class", "a", "com/b/B.class", "b"), two = library("two.jar", 1700000000000L, "com/c/C.class", "c");
        String text = text(one, two);
        assertTrue(text, text.matches("[0-9a-f]{32}"));
        assertEquals(text, text(two, one));
        assertEquals(text, text(library("later.jar", 1750000000000L, "com/b/B.class", "b", "com/a/A.class", "a", "META-INF/MANIFEST.MF", "built later"), two));
        assertNotEquals(text, text(library("newer.jar", 1700000000000L, "com/a/A.class", "a", "com/b/B.class", "newer"), two));
        assertNotEquals(text, text(one));
        assertNotEquals(text, text(one, two, library("three.jar", 1700000000000L, "com/d/D.class", "d")));
    }

    /** FIRST's project writes the time of the build into its own classes, so without this, each build would need a new installation. */
    @Test
    public void leavesOutTheTimeOfTheBuild() throws IOException {
        String its = "com/qualcomm/ftcrobotcontroller/BuildConfig.class", mine = "org/firstinspires/ftc/teamcode/Mine.class";
        String text = text(library("a.jar", 0, its, "made 2026-12-27T09:23:11.123-0600 by FIRST"));
        assertEquals(text, text(library("b.jar", 0, its, "made 2026-12-28T19:03:01.456-0600 by FIRST")));
        assertNotEquals(text, text(library("c.jar", 0, its, "made 2026-12-28T19:03:01.456-0600 by somebody")));
        assertNotEquals(text(library("d.jar", 0, mine, "2026-12-27T09:23:11.123-0600")), text(library("e.jar", 0, mine, "2026-12-28T19:03:01.456-0600")));
    }

    /** One laptop has Windows and the other one hasn't, but the project is the same. Pictures and sounds don't have lines. */
    @Test
    public void linesMayEndAsOnWindows() {
        assertEquals(sum("android {\n}\n"), sum("android {\r\n}\r\n"));
        assertNotEquals(sum("android {\n}\n"), sum("android {\n\n}\n"));
        assertNotEquals(sum("RIFF\0\n\n"), sum("RIFF\0\r\n\n"));
    }

    private static long sum(String text) {
        return Digest.sum(text.getBytes(StandardCharsets.UTF_8));
    }

    /** Each version of Android Studio brings its own Java, which writes other .class files. */
    @Test
    public void anotherJavaMakesTheSameApp() throws IOException {
        File module = laptop.newFolder("FtcRobotController");
        Path code = module.toPath().resolve("src/main/java/com/a/Arm.java");
        Files.createDirectories(code.getParent());
        Files.writeString(code, "package com.a;\n\nclass Arm {\n    int angle = 30;\n\n    enum Kind { SHORT, LONG }\n}\n");
        File one = compiled("one", module, code, "-g"), other = compiled("other", module, code, "-g:source");
        assertNotEquals(text(one), text(other));
        String text = madeOf(one, module);
        assertEquals(text, madeOf(other, module));

        // On Windows
        Files.writeString(code, Files.readString(code).replace("\n", "\r\n"));
        assertEquals(text, madeOf(other, module));

        Files.writeString(code, Files.readString(code).replace("30", "40"));
        assertNotEquals(text, madeOf(one, module));

        // Code that the build has written, for example. Then only the classes tell what is in the app.
        Files.move(code, module.toPath().resolve("Arm.java"));
        assertNotEquals(madeOf(one, module), madeOf(other, module));
        assertNotEquals(text, madeOf(one, module));
    }

    private static String madeOf(File library, File module) throws IOException {
        Digest digest = new Digest();
        digest.addModule(library, module);
        return digest.text();
    }

    /** What the build makes of this file: a library with a page in it, too. */
    private File compiled(String name, File module, Path code, String how) throws IOException {
        Path out = module.toPath().resolve("build/" + name);
        Files.createDirectories(out);
        assertEquals(0, ToolProvider.getSystemJavaCompiler().run(null, null, null, how, "-d", out.toString(), code.toString()));
        File library = new File(module, "build/" + name + ".jar");
        try (ZipOutputStream zip = new ZipOutputStream(Files.newOutputStream(library.toPath()))) {
            for (String each : new String[] {"com/a/Arm.class", "com/a/Arm$Kind.class"}) {
                zip.putNextEntry(new ZipEntry(each));
                zip.write(Files.readAllBytes(out.resolve(each)));
            }
            zip.putNextEntry(new ZipEntry("com/a/page.html"));
            zip.write("<p>\n".getBytes(StandardCharsets.UTF_8));
        }
        return library;
    }

    @Test
    public void countsFilesInFolders() throws IOException {
        Path folder = laptop.newFolder("res").toPath();
        Files.createDirectories(folder.resolve("raw"));
        Files.writeString(folder.resolve("raw/sound.txt"), "beep");
        Digest before = new Digest(), after = new Digest(), gone = new Digest();
        before.addFiles(folder.toFile(), "");
        assertTrue(before.has("raw/sound.txt"));
        assertFalse(before.has("raw/sound"));
        Files.writeString(folder.resolve("raw/sound.txt"), "boop");
        after.addFiles(folder.toFile(), "");
        assertNotEquals(before.text(), after.text());
        gone.addFiles(new File(folder.toFile(), "nothing"), "");
        assertEquals(new Digest().text(), gone.text());
    }
}
