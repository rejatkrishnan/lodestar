package io.github.rejatkrishnan.lodestar.localization;

import java.util.ArrayList;
import java.util.Collection;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Where the AprilTags are on the field.
 *
 * <p>Most tags stay in one place. Some, like the ones on the BIOBUZZ HIVEs, have more than one resting
 * place. Give those every place they can be: Lodestar tells them apart by height and by which one
 * agrees with where the robot already knows it is.
 *
 * <pre>{@code
 * TagMap map = new TagMap()
 *         .tag(20, 6.5, -58.4, -55.6, 29.5)       // id, size, x, y, height
 *         .tag(24, 6.5, -58.4,  55.6, 29.5);
 * }</pre>
 */
public final class TagMap {
    /** One tag, or one point on a group of tags. */
    public static final class Landmark {
        public final String key;

        /** Black edge to black edge, inches. For a group, how wide the group effectively is. */
        public final double size;

        /** Every place it can be: x, y and height above the floor. */
        final List<double[]> places = new ArrayList<>();

        /** How well those places are known, inches. */
        public final double uncertainty;

        Landmark(String key, double size, double uncertainty) {
            this.key = key;
            this.size = size;
            this.uncertainty = uncertainty;
        }

        /** True if the tag has more than one resting place. */
        public boolean moves() {
            return places.size() > 1;
        }

        public List<double[]> places() {
            return Collections.unmodifiableList(places);
        }
    }

    /** A group of tags that the FTC SDK reports as one detection, with points on it to use. */
    public static final class Cluster {
        public final String name;

        /** Points in the cluster's own frame and the landmarks they correspond to. */
        public final List<double[]> points = new ArrayList<>();

        public final List<Landmark> landmarks = new ArrayList<>();

        Cluster(String name) {
            this.name = name;
        }
    }

    private final Map<Integer, Landmark> tags = new LinkedHashMap<>();
    private final Map<String, Cluster> clusters = new LinkedHashMap<>();

    /** Adds a tag that stays put. */
    public TagMap tag(int id, double size, double x, double y, double height) {
        return tag(id, size, 0.25, new double[] {x, y, height});
    }

    /**
     * Adds a tag with one or more resting places.
     *
     * @param uncertainty how far off the places might be, in inches
     * @param places each is {x, y, height}
     */
    public TagMap tag(int id, double size, double uncertainty, double[]... places) {
        Landmark l = new Landmark(Integer.toString(id), size, uncertainty);
        for (double[] p : places) l.places.add(p.clone());
        tags.put(id, l);
        return this;
    }

    /**
     * Adds a point on a cluster of tags.
     *
     * @param name the cluster's name in the SDK's tag library
     * @param pointInCluster x, y and z of the point in the cluster's own frame
     * @param size how wide the cluster effectively is, in inches
     */
    public TagMap clusterPoint(
            String name, double[] pointInCluster, double size, double uncertainty, double[]... places) {
        Cluster c = clusters.get(name);
        if (c == null) {
            c = new Cluster(name);
            clusters.put(name, c);
        }
        Landmark l = new Landmark(name + "#" + c.points.size(), size, uncertainty);
        for (double[] p : places) l.places.add(p.clone());
        c.points.add(pointInCluster.clone());
        c.landmarks.add(l);
        return this;
    }

    /** The tag with this id, or null if it is not on the map. */
    public Landmark get(int id) {
        return tags.get(id);
    }

    /** The cluster with this name, or null if it is not on the map. */
    public Cluster cluster(String name) {
        return clusters.get(name);
    }

    public Collection<Landmark> tags() {
        return tags.values();
    }

    public Map<Integer, Landmark> tagsById() {
        return Collections.unmodifiableMap(tags);
    }

    public Collection<Cluster> clusters() {
        return clusters.values();
    }

    public boolean isEmpty() {
        return tags.isEmpty() && clusters.isEmpty();
    }
}
