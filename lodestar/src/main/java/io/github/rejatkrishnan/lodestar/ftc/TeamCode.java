package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.robotcore.eventloop.opmode.AnnotatedOpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeRegistrar;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import java.lang.reflect.InvocationTargetException;
import java.lang.reflect.Method;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.Iterator;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.TreeSet;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMetaAndClass;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMetaAndInstance;

/**
 * A team's classes from a file, and the programs in them. It finds them in the same way as FIRST's app does when it starts, see
 * {@code AnnotatedOpModeClassFilter} in the FTC SDK.
 */
final class TeamCode {
    /** Where FIRST's project has a team's code. */
    private static final String PACKAGE = "org.firstinspires.ftc.teamcode";

    final CodeFile from;

    /** What is wrong with single classes. The others can be used. */
    final List<String> problems = new ArrayList<>();

    private final ClassLoader loader;
    private final List<Class<?>> classes = new ArrayList<>();

    /** The programs that the team's own code has put on the list. They may be of classes that are not the team's. */
    private final Set<String> listed = new HashSet<>();

    TeamCode(CodeFile from, ClassLoader loader) {
        this.from = from;
        this.loader = loader;
        for (String name : from.classes) {
            if (name.contains("$$")) continue; // the compiler has made it, so it is not a program
            try {
                classes.add(Class.forName(name, false, loader));
            } catch (ClassNotFoundException | LinkageError e) {
                problems.add(name + " can't be used: " + e);
            }
        }
    }

    /** What is different on the Driver Station. */
    static final class Change {
        final Set<String> fresh = new TreeSet<>(), gone = new TreeSet<>();
    }

    /**
     * Puts these programs on the Driver Station's list in place of the team's others. Either all of it happens or nothing.
     *
     * @param before what came from the last file, or null if that is not there or this is it
     */
    Change replaces(TeamCode before, FirstApp app) {
        Change change = new Change();
        app.exchange((all, instances) -> {
            Listing fresh = new Listing(all, instances, app);
            for (Iterator<OpModeMetaAndClass> i = fresh.all.values().iterator(); i.hasNext(); ) {
                OpModeMetaAndClass each = i.next();
                if (isOfTheTeam(each.clazz) || before != null && before.listed.contains(each.meta.name)) i.remove();
            }
            for (Iterator<OpModeMetaAndInstance> i = fresh.instances.values().iterator(); i.hasNext(); ) {
                OpModeMetaAndInstance each = i.next();
                if (isOfTheTeam(each.instance.getClass()) || before != null && before.listed.contains(each.meta.name)) i.remove();
            }
            listed.clear();
            problems.removeAll(fresh.problems);
            fresh.add();
            problems.addAll(fresh.problems);

            change.fresh.addAll(fresh.all.keySet());
            change.fresh.addAll(fresh.instances.keySet());
            change.gone.addAll(all.keySet());
            change.gone.addAll(instances.keySet());
            Set<String> both = new HashSet<>(change.fresh);
            both.retainAll(change.gone);
            change.fresh.removeAll(both);
            change.gone.removeAll(both);
            all.clear();
            all.putAll(fresh.all);
            instances.clear();
            instances.putAll(fresh.instances);
        });
        return change;
    }

    /** Whether this is a class of the team, from this file, from an older one or from the app. */
    private boolean isOfTheTeam(Class<?> its) {
        String name = its.getName();
        return its.getClassLoader() instanceof Pushed || name.startsWith(PACKAGE) || from.classes.contains(name);
    }

    /** Marks the loaders of files like this. */
    interface Pushed {}

    /** The Driver Station's list as it is going to be. A team's code may add something to it by itself. */
    final class Listing implements AnnotatedOpModeManager {
        final Map<String, OpModeMetaAndClass> all;
        final Map<String, OpModeMetaAndInstance> instances;
        final List<String> problems = new ArrayList<>();
        private final FirstApp app;
        private final Set<Class<?>> known = new HashSet<>();
        private final Set<String> added = new HashSet<>();
        private boolean asks;

        Listing(Map<String, OpModeMetaAndClass> all, Map<String, OpModeMetaAndInstance> instances, FirstApp app) {
            this.all = new LinkedHashMap<>(all);
            this.instances = new LinkedHashMap<>(instances);
            this.app = app;
        }

        void add() {
            asks = true;
            for (Class<?> each : classes) {
                Method[] methods;
                try {
                    methods = each.getDeclaredMethods();
                } catch (LinkageError e) {
                    problems.add(each.getName() + " can't be used: " + e);
                    continue;
                }
                for (Method method : methods) if (method.isAnnotationPresent(OpModeRegistrar.class)) ask(method);
            }
            asks = false;
            for (Class<?> each : classes) if (!each.isAnnotationPresent(Disabled.class)) register(each);
        }

        private void ask(Method method) {
            int count = method.getParameterTypes().length, wants = Modifier.STATIC | Modifier.PUBLIC;
            if ((method.getModifiers() & wants) != wants || count < 1 || count > 2) return;
            Throwable wrong;
            try {
                if (count == 1) method.invoke(null, this);
                else method.invoke(null, app.context(), this);
                return;
            } catch (InvocationTargetException e) {
                wrong = e.getCause();
            } catch (IllegalAccessException | IllegalArgumentException e) {
                wrong = e;
            }
            app.log(wrong, "Pushed code");
            problems.add(method.getDeclaringClass().getName() + "." + method.getName() + " has ended with an error: " + wrong);
        }

        @Override
        public void register(Class its) {
            Class<?> each = its;
            OpModeMeta.Builder what = new OpModeMeta.Builder();
            String name, group = "";
            if (each.isAnnotationPresent(TeleOp.class)) {
                TeleOp says = each.getAnnotation(TeleOp.class);
                name = says.name();
                group = says.group();
                what.setFlavor(OpModeMeta.Flavor.TELEOP);
            } else if (each.isAnnotationPresent(Autonomous.class)) {
                Autonomous says = each.getAnnotation(Autonomous.class);
                name = says.name();
                group = says.group();
                what.setFlavor(OpModeMeta.Flavor.AUTONOMOUS);
                if (!says.preselectTeleOp().isEmpty()) what.setTransitionTarget(says.preselectTeleOp());
            } else if (each.isAnnotationPresent(Utility.class)) {
                Utility says = each.getAnnotation(Utility.class);
                name = says.name();
                what.setFlavor(OpModeMeta.Flavor.UTILITY).setDescription(says.description());
            } else {
                return;
            }
            if (name.trim().isEmpty()) name = each.getSimpleName();
            what.setName(name);
            if (!group.isEmpty()) what.setGroup(group);
            if (isFine(each) && isFine(name)) put(what, each);
        }

        @Override
        public void register(String name, Class its) {
            if (isFine(its) && isFine(name)) put(new OpModeMeta.Builder().setName(name), its);
        }

        @Override
        public void register(OpModeMeta what, Class its) {
            if (isFine(its)) put(OpModeMeta.Builder.wrap(what), its);
        }

        @Override
        public void register(String name, OpMode its) {
            if (isFine(name)) put(new OpModeMeta.Builder().setName(name), its);
        }

        @Override
        public void register(OpModeMeta what, OpMode its) {
            put(OpModeMeta.Builder.wrap(what), its);
        }

        /** FIRST's app says the same about programs that it can't start. */
        private boolean isFine(Class<?> its) {
            String wrong = !OpMode.class.isAssignableFrom(its) ? "does not extend OpMode"
                    : its.getEnclosingClass() != null && !Modifier.isStatic(its.getModifiers()) ? "is inside of another class and not static"
                    : !Modifier.isPublic(its.getModifiers()) ? "is not public" : null;
            if (wrong != null) problems.add(its.getSimpleName() + " can't be a program, because the class " + wrong + ".");
            return wrong == null;
        }

        private boolean isFine(String name) {
            if (OpModeMeta.nameIsLegalForOpMode(name, false)) return true;
            problems.add("\"" + name + "\" can't be the name of a program.");
            return false;
        }

        @SuppressWarnings("unchecked")
        private void put(OpModeMeta.Builder what, Class<?> its) {
            if (!known.add(its)) return;
            what.setSource(OpModeMeta.Source.ANDROID_STUDIO);
            if (what.group.isEmpty()) what.setGroup(OpModeMeta.DefaultGroup);
            OpModeMetaAndClass old = all.get(what.name);
            boolean isTheSame = old != null && old.clazz == (Class<?>) its && !added.contains(what.name);
            if (!isTheSame) free(what, its);
            all.put(what.name, new OpModeMetaAndClass(what.build(), (Class<OpMode>) its));
            isListed(what.name);
        }

        private void put(OpModeMeta.Builder what, OpMode its) {
            OpModeMetaAndInstance old = instances.get(what.name);
            boolean isTheSame = old != null && old.instanceOpModeRegistrar == null && !added.contains(what.name);
            if (!isTheSame) free(what, its.getClass());
            instances.put(what.name, new OpModeMetaAndInstance(what.build(), its, null));
            isListed(what.name);
        }

        private void isListed(String name) {
            added.add(name);
            if (asks) listed.add(name);
        }

        /** Two programs can't have the same name. */
        private void free(OpModeMeta.Builder what, Class<?> its) {
            String name = what.name;
            while (all.containsKey(what.name) || instances.containsKey(what.name)) what.setName(what.name + "-" + its.getSimpleName());
            if (!name.equals(what.name)) problems.add("There are two programs named \"" + name + "\", so one is \"" + what.name + "\" now.");
        }
    }
}
