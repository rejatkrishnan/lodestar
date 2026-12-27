package io.github.rejatkrishnan.lodestar.push;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import org.gradle.api.DefaultTask;
import org.gradle.api.file.ConfigurableFileCollection;
import org.gradle.api.file.RegularFileProperty;
import org.gradle.api.provider.ListProperty;
import org.gradle.api.tasks.Classpath;
import org.gradle.api.tasks.InputFiles;
import org.gradle.api.tasks.Internal;
import org.gradle.api.tasks.OutputFile;
import org.gradle.api.tasks.PathSensitive;
import org.gradle.api.tasks.PathSensitivity;
import org.gradle.api.tasks.TaskAction;

/** Writes a short text that stands for all libraries in the app, and for everything else in it that is not code. It rarely changes. */
public abstract class LibrariesTask extends DefaultTask {
    /** The end of the text if this library is there. It also takes in code, see {@link AppClasses}. */
    static final String SLOTH = " with Sloth";

    private static final String ITS_LOADER = "dev/frozenmilk/sinister/SlothTeamCodeLoader.class";

    /** The classes of all libraries. */
    @Classpath
    public abstract ConfigurableFileCollection getClasses();

    /** The folders of the project's other modules. Some of the classes come from there. */
    @Internal
    public abstract ListProperty<File> getModules();

    /** The code in these modules, and the files that say how to build them. */
    @InputFiles
    @PathSensitive(PathSensitivity.RELATIVE)
    public abstract ConfigurableFileCollection getSources();

    /** Pictures, settings, sounds, and what else libraries bring along. */
    @InputFiles
    @PathSensitive(PathSensitivity.RELATIVE)
    public abstract ConfigurableFileCollection getThings();

    /** What the team has in its own folders apart from code, and the files that say how to build the app. */
    @InputFiles
    @PathSensitive(PathSensitivity.RELATIVE)
    public abstract ConfigurableFileCollection getOwnThings();

    @OutputFile
    public abstract RegularFileProperty getText();

    @TaskAction
    public void write() throws IOException {
        Digest digest = new Digest();
        for (File each : getClasses()) {
            File module = moduleOf(each, getModules().get());
            if (module == null) {
                digest.addClasses(each);
            } else {
                digest.addModule(each, module);
                for (File its : buildFiles(module)) digest.addFiles(its, its.getName());
            }
        }
        for (File each : getThings()) digest.addFiles(each, "");
        Map<File, String> own = new LinkedHashMap<>(); // where they are counts, too: a sound in another folder is another app
        getOwnThings().getAsFileTree().visit(each -> own.put(each.getFile(), each.getPath()));
        for (Map.Entry<File, String> each : own.entrySet()) if (each.getKey().isFile()) digest.addFiles(each.getKey(), each.getValue());
        Files.writeString(getText().get().getAsFile().toPath(), digest.text() + (digest.has(ITS_LOADER) ? SLOTH : ""));
    }

    /** The folder in which the build has made this library, or null if it comes from somewhere else. */
    static File moduleOf(File library, List<File> modules) {
        File its = null;
        for (File each : modules) {
            boolean closer = its == null || each.toPath().startsWith(its.toPath());
            if (library.toPath().startsWith(each.toPath()) && closer) its = each;
        }
        return its;
    }

    /** The files in a folder that say how to build the app. Gradle's own folder ".gradle" is none of them, and it changes with each build. */
    static File[] buildFiles(File folder) {
        File[] all = folder.listFiles(each -> each.isFile() && (each.getName().endsWith(".gradle") || each.getName().endsWith(".gradle.kts")
                || each.getName().equals("gradle.properties")));
        return all == null ? new File[0] : all;
    }
}
