package io.github.rejatkrishnan.lodestar.hardware;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;

/** Files that are really there once they are written. People switch a robot off at any time, often right after it has said that something is saved. */
public final class SafeFile {
    private SafeFile() {}

    /** Puts this into a file. The old one stays until the new one is complete. */
    public static void write(File file, byte[] all) throws IOException {
        File folder = file.getParentFile(), fresh = new File(file.getPath() + ".new");
        if (folder != null && !folder.isDirectory() && !folder.mkdirs()) throw new IOException("Could not create " + folder);
        try (FileOutputStream out = new FileOutputStream(fresh)) {
            out.write(all);
            out.getFD().sync();
        }
        // A laptop with Windows only takes the new name once there is no file with it any more.
        if (!fresh.renameTo(file) && (!file.delete() || !fresh.renameTo(file))) throw new IOException("Could not write " + file);
        try (FileInputStream its = new FileInputStream(file)) {
            its.getFD().sync(); // it has its new name for good, too
        } catch (IOException e) {
            // Then it gets that a few seconds later.
        }
    }
}
