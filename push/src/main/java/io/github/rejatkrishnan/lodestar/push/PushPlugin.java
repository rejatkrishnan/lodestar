package io.github.rejatkrishnan.lodestar.push;

import com.android.build.api.artifact.ScopedArtifact;
import com.android.build.api.artifact.SingleArtifact;
import com.android.build.api.variant.ApplicationAndroidComponentsExtension;
import com.android.build.api.variant.ApplicationVariant;
import com.android.build.api.variant.ScopedArtifacts;
import java.io.File;
import java.io.IOException;
import java.io.InputStream;
import java.io.UncheckedIOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import org.gradle.api.Action;
import org.gradle.api.Plugin;
import org.gradle.api.Project;
import org.gradle.api.attributes.Attribute;
import org.gradle.api.file.Directory;
import org.gradle.api.file.FileCollection;
import org.gradle.api.provider.Provider;
import org.gradle.api.tasks.TaskProvider;

/**
 * Adds the task "push" to the build of a robot app. The first push installs the whole app. After that, a push only sends the team's own classes to
 * Lodestar in that app, which takes a few seconds.
 */
public final class PushPlugin implements Plugin<Project> {
    private static final Attribute<String> KIND = Attribute.of("artifactType", String.class);

    @Override
    public void apply(Project project) {
        project.getPluginManager().withPlugin("com.android.application", its -> {
            ApplicationAndroidComponentsExtension android = project.getExtensions().getByType(ApplicationAndroidComponentsExtension.class);
            android.onVariants(android.selector().withBuildType("debug"), (Action<ApplicationVariant>) variant -> add(project, android, variant));
        });
        addButton(project);
    }

    private static void add(Project project, ApplicationAndroidComponentsExtension android, ApplicationVariant variant) {
        String name = variant.getName(), as = Character.toUpperCase(name.charAt(0)) + name.substring(1);
        Provider<Directory> folder = project.getLayout().getBuildDirectory().dir("intermediates/lodestar/" + name);

        TaskProvider<LibrariesTask> libraries = project.getTasks().register("lodestarLibraries" + as, LibrariesTask.class, task -> {
            task.setDescription("Notes which libraries are in the app.");
            task.getClasses().from(parts(variant, "android-classes-jar"));
            for (Project each : project.getRootProject().getSubprojects()) {
                if (each == project) continue;
                task.getModules().add(each.getProjectDir());
                task.getSources().from(project.fileTree(new File(each.getProjectDir(), "src"), files -> files.include("**/*.java", "**/*.kt")),
                        LibrariesTask.buildFiles(each.getProjectDir()));
            }
            for (String kind : new String[] {"android-res", "android-assets", "android-jni", "android-manifest"}) task.getThings().from(parts(variant, kind));
            task.getOwnThings().from(project.fileTree("src", files -> files.exclude("**/*.java", "**/*.kt")), project.fileTree("libs"),
                    LibrariesTask.buildFiles(project.getProjectDir()), LibrariesTask.buildFiles(project.getRootDir()));
            task.getText().set(folder.map(its -> its.file("libraries.txt")));
        });

        TaskProvider<PartsTask> parts = project.getTasks().register("lodestarParts" + as, PartsTask.class, task -> {
            task.setDescription("Notes in the app what a push doesn't exchange.");
            task.getLibraries().set(libraries.flatMap(LibrariesTask::getText));
            task.getAppClasses().set(folder.map(its -> its.file("app-classes.txt")));
        });
        variant.getArtifacts().forScope(ScopedArtifacts.Scope.PROJECT).use(parts)
                .toGet(ScopedArtifact.CLASSES.INSTANCE, PartsTask::getJars, PartsTask::getFolders);
        if (variant.getSources().getAssets() != null) variant.getSources().getAssets().addGeneratedSourceDirectory(parts, PartsTask::getAssets);

        String push = name.equals("debug") ? "push" : "push" + as;
        project.getTasks().register(push, PushTask.class, task -> {
            task.setGroup("lodestar");
            task.setDescription("Puts your code on the robot within seconds.");
            task.getApp().set(variant.getArtifacts().get(SingleArtifact.APK.INSTANCE));
            task.getCode().set(project.getLayout().getBuildDirectory().dir("intermediates/dex/" + name + "/mergeProjectDex" + as));
            task.getAssets().set(parts.flatMap(PartsTask::getAssets));
            task.getAppClasses().set(parts.flatMap(PartsTask::getAppClasses));
            task.getAdb().set(android.getSdkComponents().getAdb());
            task.getOutputs().upToDateWhen(its -> false);
        });
    }

    /** One kind of thing from all libraries that go into the app. */
    private static FileCollection parts(ApplicationVariant variant, String kind) {
        return variant.getRuntimeConfiguration().getIncoming().artifactView(view -> {
            view.getAttributes().attribute(KIND, kind);
            view.lenient(false);
        }).getFiles();
    }

    /** Android Studio shows files like this one next to its green Run button. It gets it when it reads the project for the first time. */
    private static void addButton(Project project) {
        if (!Boolean.parseBoolean(project.getProviders().systemProperty("idea.sync.active").getOrElse("false"))) return;
        Path file = project.getRootDir().toPath().resolve(".run/Push.run.xml");
        if (Files.exists(file)) return;
        try (InputStream in = PushPlugin.class.getResourceAsStream("Push.run.xml")) {
            String text = new String(in.readAllBytes(), StandardCharsets.UTF_8);
            Files.createDirectories(file.getParent());
            Files.writeString(file, text.replace("{task}", project.getPath() + ":push"));
        } catch (IOException e) {
            throw new UncheckedIOException(e);
        }
    }
}
