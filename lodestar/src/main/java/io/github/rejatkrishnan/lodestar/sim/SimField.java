package io.github.rejatkrishnan.lodestar.sim;

import io.github.rejatkrishnan.lodestar.localization.TagMap;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/** Where the tags are right now in the simulated world, including which way each HIVE has tipped. */
public final class SimField {
    private final List<TagMap.Landmark> landmarks = new ArrayList<>();
    private final Map<TagMap.Landmark, Integer> state = new HashMap<>();
    private final double[] error = new double[3];

    public SimField(TagMap map) {
        landmarks.addAll(map.tags());
        for (TagMap.Cluster c : map.clusters()) {
            for (TagMap.Landmark l : c.landmarks) if (!landmarks.contains(l)) landmarks.add(l);
        }
    }

    public List<TagMap.Landmark> landmarks() {
        return landmarks;
    }

    /** Where a landmark is now. */
    public double[] place(TagMap.Landmark l) {
        double[] p = l.places().get(state.getOrDefault(l, 0) % l.places().size());
        return new double[] {p[0] + error[0], p[1] + error[1], p[2] + error[2]};
    }

    /** Moves every landmark whose key starts with {@code prefix} to one of its resting places. */
    public void setPlace(String prefix, int index) {
        for (TagMap.Landmark l : landmarks) if (l.key.startsWith(prefix)) state.put(l, index);
    }

    /** Moves the whole set of tags, as an imperfectly built field would. */
    public void shift(double x, double y, double z) {
        error[0] = x;
        error[1] = y;
        error[2] = z;
    }

    /** Tags can only be read from the side they face: away from the middle of the field, or toward it. */
    boolean facing(TagMap.Landmark l, double fromX, double fromY) {
        double[] p = place(l);
        // Tags in the middle of the field face outward and tags near the walls face inward.
        double middle = Math.hypot(p[0], p[1]);
        double toward = (fromX - p[0]) * p[0] + (fromY - p[1]) * p[1];
        if (middle < 30) return (fromX - p[0]) * Math.signum(p[0]) > 0;
        return toward < 0;
    }
}
