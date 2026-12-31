package io.github.rejatkrishnan.lodestar.tuning;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.localization.CameraMount;
import io.github.rejatkrishnan.lodestar.localization.TagCamera;
import io.github.rejatkrishnan.lodestar.localization.TagMap;
import io.github.rejatkrishnan.lodestar.localization.TagSighting;
import java.util.List;
import org.junit.Test;

public class PicturesTest {
    private double newest = Double.NEGATIVE_INFINITY; // the camera's newest picture
    private double now = 100;

    private final Pictures pictures = new Pictures(new TagCamera() {
        @Override
        public void collect(TagMap map, List<TagSighting> out) {}

        @Override
        public String name() {
            return "webcam";
        }

        @Override
        public CameraMount mount() {
            return null;
        }

        @Override
        public void setMount(CameraMount mount) {}

        @Override
        public double lastPicture() {
            return newest;
        }
    });

    /** @param every seconds between two pictures, or 0 if there are none */
    private void look(double seconds, double every) {
        for (int i = 0; i < Math.round(seconds / 0.010); i++) {
            now += 0.010;
            if (every > 0 && now - newest >= every - 0.001) newest = now;
            pictures.look(now);
        }
    }

    @Test
    public void countsThem() {
        look(0.5, 0);
        assertFalse(pictures.isKnown());
        assertEquals("no picture yet", pictures.toString());
        look(2, 0.050);
        assertTrue(pictures.isKnown());
        assertEquals("20 pictures per second", pictures.toString());
        look(2, 0.100);
        assertEquals("10 pictures per second", pictures.toString());
    }

    /** While somebody checks the wheels, nobody looks at the camera. */
    @Test
    public void beginsAnewAfterABreak() {
        look(2.5, 0.050);
        now += 8;
        look(0.02, 0.050);
        assertEquals("20 pictures per second", pictures.toString());
        look(1.5, 0.050);
        assertEquals("20 pictures per second", pictures.toString());
        assertFalse(pictures.isSilent());
    }

    /** A webcam takes a few seconds until its first picture. After that, one second without any is too long. */
    @Test
    public void noticesWhenThereAreNone() {
        look(5, 0);
        assertFalse(pictures.isSilent());
        look(1.5, 0);
        assertTrue(pictures.isSilent());
        assertTrue(pictures.isKnown());
        assertEquals("sends no pictures", pictures.toString());

        look(2, 0.050);
        assertFalse(pictures.isSilent());
        look(0.9, 0);
        assertFalse(pictures.isSilent());
        look(0.3, 0);
        assertTrue(pictures.isSilent());
    }

    @Test
    public void doesNotKnowThatOfEveryCamera() {
        newest = Double.NaN;
        look(10, 0);
        assertTrue(pictures.isKnown());
        assertFalse(pictures.isSilent());
        assertEquals("is there", pictures.toString());
    }
}
