package io.github.rejatkrishnan.lodestar.ftc;

import java.io.BufferedReader;
import java.io.File;
import java.io.IOException;
import java.io.InputStreamReader;
import java.util.LinkedHashSet;
import java.util.Set;
import java.util.zip.ZipEntry;
import java.util.zip.ZipFile;

/** A file with a team's own classes, as a laptop sends it to the robot: their code in Android's own language, and a list of their names. */
final class CodeFile {
    /** The list. Each line is a word that says what it is about, a space, and the rest. Words that nobody here knows are for later versions. */
    static final String LIST = "lodestar-push.txt";

    final File file;

    /** Stands for everything in the app that these classes were made with, such as FIRST's and Lodestar's. They only fit into an app with the same. */
    final String parts;

    /** When it was made, by the laptop's clock, such as "2:32:10 PM". */
    final String time;

    /** The classes that come from this file. All others come from the app, also those that are in the file and not in this list. */
    final Set<String> classes = new LinkedHashSet<>();

    CodeFile(File file) throws IOException {
        this.file = file;
        String its = "", when = "";
        try (ZipFile zip = new ZipFile(file)) {
            ZipEntry list = zip.getEntry(LIST);
            if (list == null) throw new IOException("There is no list of classes in it");
            BufferedReader in = new BufferedReader(new InputStreamReader(zip.getInputStream(list), "UTF-8"));
            for (String line; (line = in.readLine()) != null; ) {
                int space = line.indexOf(' ');
                if (space < 0) continue;
                String rest = line.substring(space + 1);
                switch (line.substring(0, space)) {
                    case "parts": its = rest; break;
                    case "time": when = rest; break;
                    case "class": classes.add(rest); break;
                    default:
                }
            }
        }
        parts = its;
        time = when;
    }
}
