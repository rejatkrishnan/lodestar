package io.github.rejatkrishnan.lodestar.dashboard;

import io.github.rejatkrishnan.lodestar.Lodestar;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.Charset;
import java.util.HashMap;
import java.util.Map;
import java.util.zip.ZipEntry;
import java.util.zip.ZipFile;

/** The web pages. They are files inside the library. */
final class Pages {
    private static final Charset UTF8 = Charset.forName("UTF-8");
    private static final String FOLDER = "lodestar/";

    private final File uploads;
    private final Map<String, byte[]> known = new HashMap<>();

    /** @param uploads the folder where OnBot Java keeps the libraries that a team has uploaded, or null if there is none */
    Pages(File uploads) {
        this.uploads = uploads;
    }

    /** One of the pages, ready to be sent. */
    synchronized byte[] read(String name) throws IOException {
        byte[] page = known.get(name);
        if (page != null) return page;
        InputStream in = Pages.class.getResourceAsStream("/" + FOLDER + name);
        if (in != null) page = all(in);
        else page = fromUploads(name);
        if (page == null) return "This page is missing from this build.".getBytes(UTF8);
        page = new String(page, UTF8).replace("{version}", Lodestar.VERSION).getBytes(UTF8);
        known.put(name, page);
        return page;
    }

    /**
     * A page of a library that was uploaded with OnBot Java. The robot keeps only the code of such a library in the form it can run, so
     * Java finds no other files of it. They are still in the .jar file that the team has uploaded.
     */
    private byte[] fromUploads(String name) {
        if (uploads == null) return null;
        File[] files = uploads.listFiles();
        if (files == null) return null;
        for (File each : files) {
            if (!each.getName().endsWith(".jar")) continue;
            try (ZipFile jar = new ZipFile(each)) {
                ZipEntry page = jar.getEntry(FOLDER + name);
                if (page != null) return all(jar.getInputStream(page));
            } catch (IOException e) {
                // Another team's library, and it is broken. The next one may be ours.
            }
        }
        return null;
    }

    private static byte[] all(InputStream from) throws IOException {
        try (InputStream in = from) {
            ByteArrayOutputStream all = new ByteArrayOutputStream();
            byte[] some = new byte[8192];
            for (int n = in.read(some); n > 0; n = in.read(some)) all.write(some, 0, n);
            return all.toByteArray();
        }
    }
}
