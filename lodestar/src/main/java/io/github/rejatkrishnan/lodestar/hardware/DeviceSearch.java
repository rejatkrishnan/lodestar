package io.github.rejatkrishnan.lodestar.hardware;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Function;
import java.util.function.Supplier;

/**
 * Looks up devices, one after another. When the robot configuration doesn't have one of them, it goes on, and says in the end which ones are
 * missing. So nobody has to find wrong names one by one.
 */
public final class DeviceSearch {
    private MissingDevices missing;

    /** Looks up something. If that is missing, the result is null. */
    public <T> T find(Supplier<T> device) {
        try {
            return device.get();
        } catch (MissingDevices e) {
            if (missing == null) missing = e;
            else missing.add(e);
            return null;
        }
    }

    /** Runs some code that looks up devices. */
    public void in(Runnable code) {
        find(() -> {
            code.run();
            return null;
        });
    }

    /** Ends the search. Throws {@link MissingDevices} if there are any. */
    public void end() {
        if (missing != null) throw missing;
    }

    /** Looks up several devices of a kind: {@code all(names, devices::motor)}. */
    public static <T> List<T> all(String[] names, Function<String, T> find) {
        DeviceSearch search = new DeviceSearch();
        List<T> found = new ArrayList<>();
        for (String name : names) found.add(search.find(() -> find.apply(name)));
        search.end();
        return found;
    }
}
