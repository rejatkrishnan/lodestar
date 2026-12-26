package io.github.rejatkrishnan.lodestar.hardware;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertThrows;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.InputStream;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

public class SafeFileTest {
    @Rule
    public final TemporaryFolder folder = new TemporaryFolder();

    private static byte[] read(File file) throws IOException {
        ByteArrayOutputStream all = new ByteArrayOutputStream();
        try (InputStream in = new FileInputStream(file)) {
            for (int c = in.read(); c >= 0; c = in.read()) all.write(c);
        }
        return all.toByteArray();
    }

    @Test
    public void replacesWhatWasThere() throws IOException {
        File file = new File(folder.getRoot(), "lodestar/robot.txt");
        SafeFile.write(file, new byte[] {1, 2, 3});
        assertArrayEquals(new byte[] {1, 2, 3}, read(file));
        SafeFile.write(file, new byte[] {4});
        assertArrayEquals(new byte[] {4}, read(file));
        assertEquals("nothing else is left", 1, file.getParentFile().list().length);
    }

    @Test
    public void keepsTheOldOneIfThereIsNoRoomForTheNewOne() throws IOException {
        File file = new File(folder.getRoot(), "robot.txt");
        SafeFile.write(file, new byte[] {1, 2, 3});
        folder.newFolder("robot.txt.new"); // so nobody can write that file
        assertThrows(IOException.class, () -> SafeFile.write(file, new byte[] {4}));
        assertArrayEquals(new byte[] {1, 2, 3}, read(file));
    }
}
