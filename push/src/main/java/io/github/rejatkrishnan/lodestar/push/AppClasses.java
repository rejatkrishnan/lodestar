package io.github.rejatkrishnan.lodestar.push;

import java.io.IOException;
import java.util.ArrayDeque;
import java.util.Deque;
import java.util.HashMap;
import java.util.Map;
import java.util.Set;
import java.util.TreeSet;

/**
 * Finds those of the team's classes that have to come from the app. FIRST's app looks for some when it starts, such as the team's own drivers for
 * sensors. The robot's configuration goes with the app's class of such a driver, so a program has to use that one, too. The same is true for every
 * class that such a class uses.
 *
 * <p>Sloth is another library that takes in a team's code. Where it is in the app, a push goes through it, and it only takes in some of the classes.
 */
final class AppClasses {
    /** The app looks for classes with annotations whose names begin like this: drivers, and what a team offers to FTC Blocks. */
    private static final String[] MARKS = {"Lcom/qualcomm/robotcore/hardware/configuration/annotations/", "Lorg/firstinspires/ftc/robotcore/external/Export",
            "Ldev/frozenmilk/sinister/loading/Pinned;"};

    /** The package that FIRST has made for teams. */
    private static final String TEAM = "org/firstinspires/ftc/teamcode/";

    private AppClasses() {}

    /**
     * @param team the team's classes by their names, which have the form com/example/Robot
     * @param sloth whether Sloth is in the app
     */
    static Set<String> in(Map<String, byte[]> team, boolean sloth) throws IOException {
        Map<String, Set<String>> texts = new HashMap<>();
        Deque<String> next = new ArrayDeque<>();
        for (Map.Entry<String, byte[]> each : team.entrySet()) {
            Set<String> its = ClassTexts.of(each.getValue());
            texts.put(each.getKey(), its);
            boolean isForSloth = !sloth || each.getKey().startsWith(TEAM);
            if (isMarked(its) || isOneOfFirsts(each.getKey()) || isListOfResources(each.getKey()) || !isForSloth) next.add(each.getKey());
        }
        Set<String> all = new TreeSet<>();
        while (!next.isEmpty()) {
            String name = next.remove();
            if (!all.add(name)) continue;
            next.addAll(ClassTexts.uses(texts.get(name), team.keySet()));
            for (String other : team.keySet()) if (other.startsWith(name + "$")) next.add(other); // those inside of it
        }
        return all;
    }

    /** A class in one of FIRST's packages may use what others can't see. For that, it has to come from the same place as FIRST's own. */
    private static boolean isOneOfFirsts(String name) {
        return name.startsWith("com/qualcomm/") || name.startsWith("org/firstinspires/ftc/") && !name.startsWith(TEAM);
    }

    /** Android numbers pictures, sounds and settings, and writes the numbers into classes named R. They have to fit to what is in the app. */
    private static boolean isListOfResources(String name) {
        return name.endsWith("/R") || name.contains("/R$");
    }

    private static boolean isMarked(Set<String> texts) {
        for (String text : texts) for (String mark : MARKS) if (text.startsWith(mark)) return true;
        return false;
    }
}
