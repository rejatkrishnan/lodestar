package io.github.rejatkrishnan.lodestar.control;

import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.geometry.Twist;
import org.junit.Test;

public class MotionObserverTest {
    /** Two loops may come so close together that the clock doesn't move on in between. Then two commands reach the wheels at once. */
    @Test
    public void twoCommandsMayComeAtOnce() {
        MotionObserver observer = new MotionObserver(DriveModel.untuned());
        double arrives = 1 + observer.latency();
        observer.measure(1, Twist.ZERO);
        observer.sent(1, new double[] {0.2, 0.2, 0.2, 0.2}, 12);
        observer.sent(1, new double[] {0.4, 0.4, 0.4, 0.4}, 12);
        observer.measure(arrives, Twist.ZERO);
        observer.measure(arrives + 0.02, new Twist(2, 0, 0));
        double speed = observer.velocity().vx;
        assertTrue(speed + " in/s", speed > 1 && speed < 6);
    }
}
