package io.github.rejatkrishnan.lodestar.push;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.time.LocalTime;
import java.time.format.DateTimeFormatter;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.stream.Collectors;
import java.util.stream.Stream;
import org.gradle.api.DefaultTask;
import org.gradle.api.GradleException;
import org.gradle.api.file.DirectoryProperty;
import org.gradle.api.file.RegularFileProperty;
import org.gradle.api.tasks.InputDirectory;
import org.gradle.api.tasks.InputFile;
import org.gradle.api.tasks.Internal;
import org.gradle.api.tasks.PathSensitive;
import org.gradle.api.tasks.PathSensitivity;
import org.gradle.api.tasks.TaskAction;
import org.gradle.work.DisableCachingByDefault;

/** Puts the team's code on the robot: only that if it fits into the app that is there, and the whole app otherwise. */
@DisableCachingByDefault(because = "It has to happen each time")
public abstract class PushTask extends DefaultTask {
    /** The folder with the whole app. */
    @InputDirectory
    @PathSensitive(PathSensitivity.RELATIVE)
    public abstract DirectoryProperty getApp();

    /** The team's classes as Android wants them. The build of the app has left them here. */
    @Internal
    public abstract DirectoryProperty getCode();

    /** The app with the text that stands for its parts. */
    @InputDirectory
    @PathSensitive(PathSensitivity.RELATIVE)
    public abstract DirectoryProperty getAssets();

    /** The classes that a push leaves to the app. */
    @InputFile
    @PathSensitive(PathSensitivity.NONE)
    public abstract RegularFileProperty getAppClasses();

    @Internal
    public abstract RegularFileProperty getAdb();

    @TaskAction
    public void push() throws IOException {
        long start = System.nanoTime();
        String parts = Files.readString(getAssets().get().getAsFile().toPath().resolve(PartsTask.FILE)).trim();
        new Push(new Adb(getAdb().get().getAsFile()), getLogger()::lifecycle).push(parts, () -> pack(parts), apk());
        getLogger().lifecycle(String.format(Locale.ROOT, "That took %.1f s.", (System.nanoTime() - start) / 1e9));
    }

    private File apk() {
        File[] all = getApp().get().getAsFile().listFiles((folder, name) -> name.endsWith(".apk"));
        if (all == null || all.length != 1) throw new GradleException("There should be one app in " + getApp().get().getAsFile());
        return all[0];
    }

    private byte[] pack(String parts) throws IOException {
        List<Path> files;
        try (Stream<Path> all = Files.walk(getCode().get().getAsFile().toPath())) {
            files = all.filter(each -> each.toString().endsWith(".dex")).sorted().collect(Collectors.toList());
        }
        if (files.isEmpty()) throw new GradleException("There is no code in " + getCode().get().getAsFile());
        List<byte[]> code = new ArrayList<>();
        for (Path each : files) code.add(Files.readAllBytes(each));
        return CodePack.of(code, parts, new HashSet<>(Files.readAllLines(getAppClasses().get().getAsFile().toPath())),
                LocalTime.now().format(DateTimeFormatter.ofPattern("h:mm:ss a", Locale.ENGLISH)));
    }
}
