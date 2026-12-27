package io.github.rejatkrishnan.lodestar.push;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.util.List;
import java.util.Set;
import java.util.zip.ZipEntry;
import java.util.zip.ZipOutputStream;

/** Makes the file that goes to the robot: the team's code, and a list. What the list means: CodeFile in the library. */
final class CodePack {
    static final String LIST = "lodestar-push.txt";

    private CodePack() {}

    /**
     * @param code the team's classes in .dex files
     * @param parts stands for everything in the app that these classes were made with
     * @param forTheApp the names of those classes that the robot takes from the app
     * @param time what somebody at the robot gets to know about the time of the push
     */
    static byte[] of(List<byte[]> code, String parts, Set<String> forTheApp, String time) throws IOException {
        StringBuilder list = new StringBuilder("format 1\nparts " + parts + "\ntime " + time + "\n");
        ByteArrayOutputStream file = new ByteArrayOutputStream();
        try (ZipOutputStream zip = new ZipOutputStream(file)) {
            int i = 1;
            for (byte[] each : code) {
                zip.putNextEntry(new ZipEntry(i == 1 ? "classes.dex" : "classes" + i + ".dex"));
                zip.write(each);
                i++;
                for (String name : DexNames.in(each)) if (!isForTheApp(name, forTheApp)) list.append("class ").append(name).append('\n');
            }
            zip.putNextEntry(new ZipEntry(LIST));
            zip.write(list.toString().getBytes(StandardCharsets.UTF_8));
        }
        return file.toByteArray();
    }

    /** Android's compiler makes classes of its own out of a class, such as Robot$$ExternalSyntheticLambda0. They stay together. */
    private static boolean isForTheApp(String name, Set<String> forTheApp) {
        int made = name.indexOf("$$");
        return forTheApp.contains(name) || made > 0 && forTheApp.contains(name.substring(0, made));
    }
}
