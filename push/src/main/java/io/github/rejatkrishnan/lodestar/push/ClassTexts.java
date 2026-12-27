package io.github.rejatkrishnan.lodestar.push;

import java.io.ByteArrayInputStream;
import java.io.DataInputStream;
import java.io.IOException;
import java.util.HashSet;
import java.util.Set;

/** All names and other texts in a .class file. They tell which classes and annotations it uses. */
final class ClassTexts {
    private ClassTexts() {}

    static Set<String> of(byte[] file) throws IOException {
        Set<String> texts = new HashSet<>();
        for (String each : numbered(new DataInputStream(new ByteArrayInputStream(file)))) if (each != null) texts.add(each);
        return texts;
    }

    /** The file that this class was written in, such as "Robot.java". Null if it doesn't say. */
    static String source(byte[] file) throws IOException {
        DataInputStream in = new DataInputStream(new ByteArrayInputStream(file));
        String[] texts = numbered(in);
        in.skipBytes(6); // what kind of class it is, its own name, and what it extends
        in.skipBytes(2 * in.readUnsignedShort()); // what it implements
        for (int fieldsThenMethods = 0; fieldsThenMethods < 2; fieldsThenMethods++) {
            for (int left = in.readUnsignedShort(); left > 0; left--) {
                in.skipBytes(6);
                for (int notes = in.readUnsignedShort(); notes > 0; notes--) {
                    in.skipBytes(2);
                    in.skipBytes(in.readInt());
                }
            }
        }
        for (int notes = in.readUnsignedShort(); notes > 0; notes--) {
            String kind = texts[in.readUnsignedShort()];
            int length = in.readInt();
            if ("SourceFile".equals(kind)) return texts[in.readUnsignedShort()];
            in.skipBytes(length);
        }
        return null;
    }

    /** The texts at their numbers. The other parts of the file name them by these. */
    private static String[] numbered(DataInputStream in) throws IOException {
        if (in.readInt() != 0xCAFEBABE) throw new IOException("This is not a .class file");
        in.readInt(); // its version
        String[] texts = new String[in.readUnsignedShort()];
        for (int i = 1; i < texts.length; i++) {
            int kind = in.readUnsignedByte();
            switch (kind) {
                case 1: texts[i] = in.readUTF(); break;
                case 3: case 4: in.readInt(); break; // int, float
                case 5: case 6: in.readLong(); i++; break; // long, double: they count twice
                case 7: case 8: case 16: case 19: case 20: in.readUnsignedShort(); break; // something with a name
                case 9: case 10: case 11: case 12: case 17: case 18: in.readInt(); break; // two such things
                case 15: in.readUnsignedByte(); in.readUnsignedShort(); break;
                default: throw new IOException("Java has something new in its classes: " + kind);
            }
        }
        return texts;
    }

    /** Which of these classes a file uses. Their names have the form com/example/Robot. */
    static Set<String> uses(Set<String> texts, Set<String> classes) {
        Set<String> used = new HashSet<>();
        for (String text : texts) {
            if (classes.contains(text)) used.add(text);
            for (int from = text.indexOf('L'); from >= 0; from = text.indexOf('L', from + 1)) { // such as (Lcom/example/Robot;)V
                int to = from + 1;
                while (to < text.length() && text.charAt(to) != ';' && text.charAt(to) != '<') to++;
                String name = text.substring(from + 1, to);
                if (classes.contains(name)) used.add(name);
            }
        }
        return used;
    }
}
