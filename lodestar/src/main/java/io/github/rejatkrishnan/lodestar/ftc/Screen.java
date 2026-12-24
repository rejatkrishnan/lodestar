package io.github.rejatkrishnan.lodestar.ftc;

import java.lang.reflect.InvocationHandler;
import java.lang.reflect.InvocationTargetException;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;
import java.text.DecimalFormat;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.firstinspires.ftc.robotcore.external.Func;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Keeps a copy of what an OpMode writes on the Driver Station, so that the dashboard can show it, too. In the simulator
 * there is no Driver Station, and the copy is all there is.
 *
 * <p>The interface for telemetry gets longer with new versions of the FTC SDK. So this stands in for it while the program
 * runs, and does not implement it.
 */
final class Screen {
    /** What the SDK puts between a caption and its value, and between the values in one line. */
    private static final String AFTER_CAPTION = " : ", BETWEEN = " | ";

    private static final class Entry {
        String caption;
        Object[] value; // just as it was given, or null for a line
        final List<Entry> rest = new ArrayList<>(); // what else is in the line

        Entry(Object caption, Object[] value) {
            this.caption = String.valueOf(caption);
            this.value = value;
        }

        String text() {
            if (value != null) return caption + AFTER_CAPTION + text(value);
            StringBuilder all = new StringBuilder(caption);
            for (int i = 0; i < rest.size(); i++) all.append(i == 0 ? "" : BETWEEN).append(rest.get(i).text());
            return all.toString();
        }

        /** A value, or a format and what goes into it. Either can come from a function. */
        private static String text(Object[] value) {
            if (value.length > 1) {
                Object[] in = value[1] instanceof Func ? new Object[] {now(value[1])} : (Object[]) value[1];
                return String.format((String) value[0], in);
            }
            Object v = now(value[0]);
            if (v == null) return "";
            return v instanceof Double || v instanceof Float ? new DecimalFormat("0.####").format(v) : v.toString();
        }

        private static Object now(Object value) {
            return value instanceof Func ? ((Func<?>) value).value() : value;
        }
    }

    private final List<Entry> entries = new ArrayList<>();

    /**
     * Gives an empty screen to write on.
     *
     * @param real where everything goes as well, or null
     */
    Telemetry over(Telemetry real) {
        entries.clear();
        return (Telemetry) standIn(Telemetry.class, new Handler(real, entries, null, null));
    }

    /** What is on it, as the Driver Station shows it. */
    List<String> lines() {
        List<String> all = new ArrayList<>();
        for (Entry e : entries) all.add(e.text());
        return all;
    }

    private static Object standIn(Class<?> type, Handler handler) {
        return Proxy.newProxyInstance(Screen.class.getClassLoader(), new Class<?>[] {type}, handler);
    }

    /** Stands in for the telemetry itself, or for one line or value in it. */
    private static final class Handler implements InvocationHandler {
        private final Object real;
        private final List<Entry> list; // where new entries go
        private final Entry entry;
        private final List<Entry> home; // where the entry itself is

        Handler(Object real, List<Entry> list, Entry entry, List<Entry> home) {
            this.real = real;
            this.list = list;
            this.entry = entry;
            this.home = home;
        }

        @Override
        public Object invoke(Object self, Method method, Object[] args) throws Throwable {
            if (method.getDeclaringClass() == Object.class) return method.invoke(this, args);
            Entry added = null;
            switch (method.getName()) {
                case "addLine":
                    added = new Entry(args == null ? "" : args[0], null);
                    break;
                case "addData":
                    added = new Entry(args[0], Arrays.copyOfRange(args, 1, args.length));
                    break;
                case "setCaption":
                    entry.caption = String.valueOf(args[0]);
                    break;
                case "setValue":
                    entry.value = args;
                    break;
                case "removeItem":
                case "removeLine":
                    Handler of = (Handler) Proxy.getInvocationHandler(args[0]);
                    of.home.remove(of.entry);
                    args = new Object[] {of.real};
                    break;
                case "clear":
                case "clearAll":
                    list.clear();
                    break;
                default:
            }
            Object answer = real == null ? null : pass(method, args);
            Class<?> type = method.getReturnType();
            if (added != null) {
                list.add(added);
                return standIn(type, new Handler(answer, type == Telemetry.Line.class ? added.rest : list, added, list));
            }
            if (type == Telemetry.Item.class) return self;
            if (answer != null || type == void.class) return answer;
            // The log is not copied.
            if (type.isInterface()) return standIn(type, new Handler(null, new ArrayList<>(), null, null));
            return type == boolean.class ? (Object) false : type == int.class ? (Object) 0 : null;
        }

        private Object pass(Method method, Object[] args) throws Throwable {
            try {
                return method.invoke(real, args);
            } catch (InvocationTargetException e) {
                throw e.getCause();
            }
        }
    }
}
