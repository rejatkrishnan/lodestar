package io.github.rejatkrishnan.lodestar.ftc;

import java.io.File;
import java.lang.reflect.Field;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

/**
 * Another library that takes in a team's code while the app runs: https://github.com/Dairy-Foundation/Sloth. Pedro Pathing 3 brings it along. Where it
 * is in the app, the team's classes and the list of programs belong to it, and other libraries get them from there. So what somebody pushes goes
 * through it, too.
 */
final class Sloth {
    private static final String LOADER = "dev.frozenmilk.sinister.SlothTeamCodeLoader";

    private Sloth() {}

    /** It takes in every file that somebody puts here. Null if it isn't in the app. */
    static File folder() {
        try {
            Class.forName(LOADER, false, Sloth.class.getClassLoader());
            return new File(AppUtil.FIRST_FOLDER, "dairy/sloth");
        } catch (ClassNotFoundException | LinkageError e) {
            return null;
        }
    }

    /** Whether the team's classes come from this file now. */
    static boolean uses(File file) {
        try {
            Class<?> loader = Class.forName(LOADER, false, Sloth.class.getClassLoader());
            Object event = value(loader, "loadEvent"), loaded = value(loader, "loadedFile");
            return event != null && loaded instanceof File && ((File) loaded).getName().equals(file.getName())
                    && String.valueOf(event.getClass().getMethod("getStage").invoke(event)).equals("Released");
        } catch (ReflectiveOperationException | LinkageError e) {
            return false;
        }
    }

    private static Object value(Class<?> of, String name) throws ReflectiveOperationException {
        Field field = of.getDeclaredField(name);
        field.setAccessible(true);
        return field.get(null);
    }
}
