package io.github.rejatkrishnan.lodestar.hardware;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.nio.ByteBuffer;
import java.nio.charset.CharacterCodingException;
import java.nio.charset.Charset;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/** A folder with a team's Java files. */
public class CodeFolder implements CodeFiles {
    private static final Charset UTF8 = Charset.forName("UTF-8"), OLD = Charset.forName("ISO-8859-1");

    protected final File folder;

    public CodeFolder(File folder) {
        this.folder = folder;
    }

    @Override
    public List<String> files() {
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

    /** What is in a file, with "\n" at the end of each line, or null if there is none. */
    @Override
    public String read(String file) {
        try {
            return files().contains(file) ? new Text(new File(folder, file)).words : null;
        } catch (IOException e) {
            return null;
        }
    }

    @Override
    public synchronized String write(String file, String before, String after) {
        String name = nameOf(file);
        if (after == null || !files().contains(file)) return "There is no file " + name + " any more.";
        try {
            File place = new File(folder, file);
            Text t = new Text(place);
            if (!t.words.equals(before)) return name + " was changed somewhere else. Open it again.";
            String all = t.windows ? after.replace("\n", "\r\n") : after;
            if (!t.letters.newEncoder().canEncode(all)) return name + " cannot hold all of these letters. Copy the code instead.";
            save(place, all.getBytes(t.letters));
            return null;
        } catch (IOException e) {
            return name + " could not be saved: " + e.getMessage();
        }
    }

    /** Puts this into a file instead of what was in it. */
    protected void save(File file, byte[] all) throws IOException {
        try (OutputStream out = new FileOutputStream(file)) {
            out.write(all);
        }
    }

    /** The name of a file without its folders. */
    protected static String nameOf(String file) {
        return file.substring(file.lastIndexOf('/') + 1);
    }

    /** A file as it is right now. */
    private static final class Text {
        final Charset letters;
        final boolean windows; // lines end as Windows likes it
        final String words;

        Text(File file) throws IOException {
            byte[] bytes = bytes(file);
            Charset how = UTF8;
            String all;
            try {
                all = how.newDecoder().decode(ByteBuffer.wrap(bytes)).toString();
            } catch (CharacterCodingException e) { // an old file. This way every letter stays as it is.
                how = OLD;
                all = new String(bytes, how);
            }
            letters = how;
            windows = all.contains("\r\n");
            words = all.replace("\r\n", "\n");
        }
    }

    /** Everything that is in a file. */
    protected static byte[] bytes(File file) throws IOException {
        try (InputStream in = new FileInputStream(file)) {
            ByteArrayOutputStream all = new ByteArrayOutputStream();
            byte[] some = new byte[8192];
            for (int n = in.read(some); n > 0; n = in.read(some)) all.write(some, 0, n);
            return all.toByteArray();
        }
    }
}
