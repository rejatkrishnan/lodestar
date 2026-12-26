package io.github.rejatkrishnan.lodestar.dashboard;

import io.github.rejatkrishnan.lodestar.path.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Paths that were drawn in the path maker, for programs that are not written in Java. The path maker writes them down as Java code. This
 * reads them from there.
 */
public final class DrawnPaths {
    private final List<PathCode.Found> all;

    /** @param code what the path maker has written */
    public DrawnPaths(String code) {
        all = new PathCode(code, new PathCode.Project() {
            @Override
            public String codeOf(String className) {
                return null;
            }

            @Override
            public double length() {
                return 18;
            }

            @Override
            public double width() {
                return 18;
            }
        }).paths();
    }

    /** The names of all paths, from top to bottom. */
    public List<String> names() {
        List<String> names = new ArrayList<>();
        for (PathCode.Found each : all) if (each.name != null) names.add(each.name);
        return names;
    }

    private PathCode.Found find(String name) {
        for (PathCode.Found each : all) if (each.name != null && simple(each.name).equals(simple(name))) return each;
        return null;
    }

    /** Nobody should have to care for spaces and capital letters. */
    private static String simple(String name) {
        return name.replaceAll("\\s+", "").toLowerCase(Locale.US);
    }

    /** The path with this name, or null if there is none, or none that a robot could drive. */
    public Path path(String name) {
        PathCode.Found its = find(name);
        return its == null ? null : its.path;
    }

    /** What is wrong with the path of this name, or null if nothing is, or if there is none. */
    public String problem(String name) {
        PathCode.Found its = find(name);
        if (its == null || its.path != null) return null;
        return "line " + its.problemLine + ": " + (its.problem == null ? "it depends on itself" : its.problem);
    }
}
