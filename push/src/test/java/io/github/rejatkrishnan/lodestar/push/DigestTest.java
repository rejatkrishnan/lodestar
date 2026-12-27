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
