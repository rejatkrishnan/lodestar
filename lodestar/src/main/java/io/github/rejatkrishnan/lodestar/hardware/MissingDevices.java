package io.github.rejatkrishnan.lodestar.hardware;

import java.util.ArrayList;
import java.util.Collection;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

/** Names in Robot.java that the robot configuration does not have. Its message says all of them, see {@link DeviceSearch}. */
public final class MissingDevices extends IllegalArgumentException {
    /** For each kind of device, such as "motor", which names are missing, and which ones there are. */
    private final transient Map<String, Set<String>> missing = new LinkedHashMap<>(), there = new LinkedHashMap<>();

    /** What the configuration has under a name instead. */
    private final transient Map<String, String> instead = new LinkedHashMap<>();

    /**
     * @param kind what somebody was looking for, such as "motor"
     * @param there the names that the configuration has for that
     * @param instead what it has under the missing name, such as "Servo", or null
     */
    public MissingDevices(String kind, String name, Collection<String> there, String instead) {
        this.missing.put(kind, new LinkedHashSet<>());
        this.missing.get(kind).add(name);
        this.there.put(kind, new LinkedHashSet<>(there));
        if (instead != null) this.instead.put(name, instead);
    }

    /** Takes over what else is missing. */
    void add(MissingDevices more) {
        for (Map.Entry<String, Set<String>> each : more.missing.entrySet()) {
            Set<String> names = missing.get(each.getKey());
            if (names == null) missing.put(each.getKey(), each.getValue());
            else names.addAll(each.getValue());
        }
        there.putAll(more.there);
        instead.putAll(more.instead);
    }

    @Override
    public String getMessage() {
        List<String> parts = new ArrayList<>();
        int count = 0;
        for (Map.Entry<String, Set<String>> each : missing.entrySet()) {
            List<String> names = new ArrayList<>();
            for (String name : each.getValue()) names.add('"' + name + '"');
            parts.add("no " + each.getKey() + " called " + join(names, " or "));
            count += names.size();
        }
        StringBuilder all = new StringBuilder("There is ").append(join(parts, " and ")).append(" in the robot configuration.");
        for (Map.Entry<String, String> each : instead.entrySet()) {
            all.append(" There, \"").append(each.getKey()).append("\" is something else: ").append(each.getValue()).append('.');
        }
        for (Map.Entry<String, Set<String>> each : there.entrySet()) {
            String kind = each.getKey();
            if (each.getValue().isEmpty()) all.append(" It has no ").append(kind).append(" at all.");
            else all.append(" Its ").append(kind).append(kind.endsWith("S") ? ": " : "s: ").append(join(each.getValue(), ", ")).append('.');
        }
        return all.append(count > 1 ? " Fix them" : " Fix it").append(" in Robot.java, or in Configure Robot on the Driver Station.").toString();
    }

    private static String join(Collection<String> parts, String last) {
        StringBuilder all = new StringBuilder();
        int i = 0;
        for (String each : parts) {
            if (i > 0) all.append(i == parts.size() - 1 ? last : ", ");
            all.append(each);
            i++;
        }
        return all.toString();
    }
}
