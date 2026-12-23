package io.github.rejatkrishnan.lodestar.ftc;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.robotcore.external.android.util.Size;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.junit.Test;

/** The FTC SDK has lens data for a few webcams. Lodestar has to notice when it has none for this one. */
public class WebcamLensTest {
    private static final Size PICTURE = new Size(640, 480);

    @Test
    public void noticesALensThatNobodyKnows() {
        WebcamTags.Lens lens = new WebcamTags.Lens();
        assertTrue(lens.known); // until the camera has started
        lens.init(640, 480, null);
        assertFalse(lens.known);
        lens.init(640, 480, new CameraCalibration(null, PICTURE, 822.3f, 822.3f, 319.5f, 242.5f, new float[8], false, false));
        assertTrue(lens.known);
        lens.init(640, 480, CameraCalibration.forUnavailable(null, PICTURE));
        assertFalse(lens.known);
    }
}
