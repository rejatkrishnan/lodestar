package io.github.rejatkrishnan.lodestar.push;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.util.Arrays;
import java.util.List;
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

    /** One of the project's modules may sit in the folder of another one. */
    @Test
    public void knowsWhichModuleALibraryComesFrom() {
        File robot = new File("/project/FtcRobotController"), arms = new File("/project/parts/arms"), parts = new File("/project/parts");
        List<File> modules = Arrays.asList(robot, arms, parts);
        assertEquals(robot, LibrariesTask.moduleOf(new File("/project/FtcRobotController/build/intermediates/classes.jar"), modules));
        assertEquals(arms, LibrariesTask.moduleOf(new File("/project/parts/arms/build/libs/arms.jar"), modules));
        assertEquals(parts, LibrariesTask.moduleOf(new File("/project/parts/build/libs/parts.jar"), modules));
        assertNull(LibrariesTask.moduleOf(new File("/home/.gradle/caches/RobotCore-12.0.0.jar"), modules));
        assertNull(LibrariesTask.moduleOf(new File("/project/FtcRobotController2/build/classes.jar"), modules));
    }
}
