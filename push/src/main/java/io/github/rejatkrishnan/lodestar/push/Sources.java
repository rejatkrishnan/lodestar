package io.github.rejatkrishnan.lodestar.push;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.stream.Collectors;
import java.util.stream.Stream;

/**
 * The code in one module of a project, such as FtcRobotController. Two laptops with the same code make the same app of it. Their .class files are
 * not the same, though, because each version of Android Studio brings its own Java.
 */
final class Sources {
    private final Map<String, List<File>> all = new HashMap<>(); // by names such as com/example/Robot.java

    /** @param module its folder. Code that is somewhere else than in src/main/java or the like is left out. */
    Sources(File module) throws IOException {
        Path root = module.toPath().resolve("src");
        if (!Files.isDirectory(root)) return;
        List<Path> files;
        try (Stream<Path> its = Files.walk(root)) {
            files = its.filter(each -> isCode(each.toString())).collect(Collectors.toList());
        }
        for (Path each : files) {
            Path its = root.relativize(each);
            if (its.getNameCount() < 3) continue;
            String name = its.subpath(2, its.getNameCount()).toString().replace('\\', '/');
            all.computeIfAbsent(name, any -> new ArrayList<>()).add(each.toFile());
        }
    }

    static boolean isCode(String file) {
        return file.endsWith(".java") || file.endsWith(".kt");
    }

    /**
     * @param name of a compiled class, such as com/example/Robot$Arm.class
     * @param file the file that it was written in, such as Robot.java, or null
     * @return the name that this code has here, or null if it is somewhere else, for example because the build has written it
     */
    String of(String name, String file) {
        String its = name.substring(0, name.lastIndexOf('/') + 1) + file;
        return all.containsKey(its) ? its : null;
    }

    /** More than one if there are other ones for other builds of the app. */
    List<File> files(String name) {
        return all.get(name);
    }
}
