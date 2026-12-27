package io.github.rejatkrishnan.lodestar.push;

import static org.junit.Assert.assertEquals;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.util.Set;
import java.util.TreeSet;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

/** What the task looks at in a project. */
public class LibrariesTaskTest {
    @Rule
    public final TemporaryFolder project = new TemporaryFolder();

    /** Gradle writes into its folder ".gradle" during each build. If that counted, each push would install the whole app. */
    @Test
    public void onlyFilesSayHowToBuildTheApp() throws IOException {
        for (String each : new String[] {"build.gradle", "build.dependencies.gradle", "settings.gradle.kts", "gradle.properties", "local.properties", "README.md"}) {
            Files.writeString(project.getRoot().toPath().resolve(each), "text");
        }
        project.newFolder(".gradle");
        project.newFolder("gradle");
        Set<String> names = new TreeSet<>();
        for (File each : LibrariesTask.buildFiles(project.getRoot())) names.add(each.getName());
        assertEquals("[build.dependencies.gradle, build.gradle, gradle.properties, settings.gradle.kts]", names.toString());
        assertEquals(0, LibrariesTask.buildFiles(new File(project.getRoot(), "nowhere")).length);
    }
}
