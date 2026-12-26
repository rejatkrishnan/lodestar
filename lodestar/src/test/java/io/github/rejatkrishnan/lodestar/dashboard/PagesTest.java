package io.github.rejatkrishnan.lodestar.dashboard;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.Lodestar;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.util.zip.ZipEntry;
import java.util.zip.ZipOutputStream;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

/** Where the web pages come from. */
public class PagesTest {
    @Rule
    public final TemporaryFolder folder = new TemporaryFolder();

    private static String text(Pages pages, String name) throws IOException {
        return new String(pages.read(name), StandardCharsets.UTF_8);
    }

    private void jar(String name, String file, String text) throws IOException {
        try (ZipOutputStream out = new ZipOutputStream(new FileOutputStream(new File(folder.getRoot(), name)))) {
            out.putNextEntry(new ZipEntry(file));
            out.write(text.getBytes(StandardCharsets.UTF_8));
        }
    }

    @Test
    public void theyAreInTheLibrary() throws IOException {
        String page = text(new Pages(null), "dashboard.html");
        assertTrue(page.contains("<title>Lodestar dashboard</title>"));
        assertTrue(page.contains(Lodestar.VERSION));
    }

    /** OnBot Java makes another file out of an uploaded library, which has only its code in it. */
    @Test
    public void theyAreInTheUploadedLibrary() throws IOException {
        try (FileOutputStream broken = new FileOutputStream(new File(folder.getRoot(), "broken.jar"))) {
            broken.write(new byte[] {1, 2, 3});
        }
        jar("another.jar", "their/page.html", "another library");
        jar("lodestar.jar", "lodestar/page.html", "Lodestar {version} \u2026");
        assertTrue(new File(folder.getRoot(), "lodestar_jar").mkdir());
        assertEquals("Lodestar " + Lodestar.VERSION + " \u2026", text(new Pages(folder.getRoot()), "page.html"));
    }

    @Test
    public void saysWhenThereIsNone() throws IOException {
        jar("another.jar", "their/page.html", "another library");
        for (File uploads : new File[] {null, folder.getRoot(), new File(folder.getRoot(), "none")}) {
            assertEquals("This page is missing from this build.", text(new Pages(uploads), "page.html"));
        }
    }
}
