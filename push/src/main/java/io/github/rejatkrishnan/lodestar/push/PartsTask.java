package io.github.rejatkrishnan.lodestar.push;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Enumeration;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.TreeMap;
import java.util.stream.Collectors;
import java.util.stream.Stream;
import java.util.zip.ZipEntry;
import java.util.zip.ZipFile;
import org.gradle.api.DefaultTask;
import org.gradle.api.file.Directory;
import org.gradle.api.file.DirectoryProperty;
import org.gradle.api.file.RegularFile;
import org.gradle.api.file.RegularFileProperty;
import org.gradle.api.provider.ListProperty;
import org.gradle.api.tasks.Classpath;
import org.gradle.api.tasks.InputFile;
import org.gradle.api.tasks.OutputDirectory;
import org.gradle.api.tasks.OutputFile;
import org.gradle.api.tasks.PathSensitive;
import org.gradle.api.tasks.PathSensitivity;
import org.gradle.api.tasks.TaskAction;

/** Writes a text into the app that stands for everything in it that a push doesn't exchange. So the robot can say whether a push fits. */
public abstract class PartsTask extends DefaultTask {
    /** Where the robot looks for it. */
    static final String FILE = "lodestar/parts.txt";

    @InputFile
    @PathSensitive(PathSensitivity.NONE)
    public abstract RegularFileProperty getLibraries();

    /** The team's own classes. */
    @Classpath
    public abstract ListProperty<RegularFile> getJars();

    @Classpath
    public abstract ListProperty<Directory> getFolders();

    /** Becomes a part of the app. */
    @OutputDirectory
    public abstract DirectoryProperty getAssets();

    /** Those of the team's classes that a push leaves to the app, one in each line. */
    @OutputFile
    public abstract RegularFileProperty getAppClasses();

    @TaskAction
    public void write() throws IOException {
        Map<String, byte[]> team = new TreeMap<>();
        for (Directory each : getFolders().get()) read(each.getAsFile(), team);
        for (RegularFile each : getJars().get()) read(each.getAsFile(), team);
        String libraries = Files.readString(getLibraries().get().getAsFile().toPath());
        Set<String> forTheApp = AppClasses.in(team, libraries.endsWith(LibrariesTask.SLOTH));

        Digest digest = new Digest();
        digest.add(libraries);
        List<String> names = new ArrayList<>();
        for (String each : forTheApp) {
            digest.add(each + " " + Digest.sumOfClass(each + ".class", team.get(each)));
            names.add(each.replace('/', '.'));
        }
        Path file = getAssets().get().getAsFile().toPath().resolve(FILE);
        Files.createDirectories(file.getParent());
        Files.writeString(file, digest.text() + "\n");
        Files.write(getAppClasses().get().getAsFile().toPath(), names);
    }

    private static void read(File from, Map<String, byte[]> team) throws IOException {
        if (from.isDirectory()) {
            Path root = from.toPath();
            List<Path> files;
            try (Stream<Path> all = Files.walk(root)) {
                files = all.filter(each -> each.toString().endsWith(".class")).collect(Collectors.toList());
            }
            for (Path each : files) team.put(name(root.relativize(each).toString().replace('\\', '/')), Files.readAllBytes(each));
        } else if (from.isFile()) {
            try (ZipFile zip = new ZipFile(from)) {
                for (Enumeration<? extends ZipEntry> all = zip.entries(); all.hasMoreElements(); ) {
                    ZipEntry each = all.nextElement();
                    if (each.getName().endsWith(".class")) team.put(name(each.getName()), zip.getInputStream(each).readAllBytes());
                }
            }
        }
    }

    private static String name(String file) {
        return file.substring(0, file.length() - ".class".length());
    }
}
