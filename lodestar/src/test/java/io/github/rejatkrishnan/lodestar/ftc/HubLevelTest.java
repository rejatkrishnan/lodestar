package io.github.rejatkrishnan.lodestar.ftc;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.ImuOrientationOnRobot;
import com.qualcomm.robotcore.hardware.QuaternionBasedImuHelper;
import java.lang.reflect.Proxy;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngularVelocity;
import org.firstinspires.ftc.robotcore.external.navigation.Quaternion;
import org.junit.Test;

/** Puts a make-believe hub on a robot that leans and turns, and lets the SDK's own code turn that into readings. */
public class HubLevelTest {
    private static final double[][] FLAT = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};

    /** What the SDK's RevHubOrientationOnRobot says for logo up and USB forward. That class needs Android to run. */
    private static final ImuOrientationOnRobot UP_FORWARD = new ImuOrientationOnRobot() {
        private final Quaternion turned = new Quaternion((float) Math.sqrt(0.5), 0, 0, (float) -Math.sqrt(0.5), 0);

        @Override
        public Quaternion imuCoordinateSystemOrientationFromPerspectiveOfRobot() {
            return turned;
        }

        @Override
        public Quaternion imuRotationOffset() {
            return Quaternion.identityQuaternion();
        }

        @Override
        public Quaternion angularVelocityTransform() {
            return turned;
        }
    };

    private final QuaternionBasedImuHelper sdk = new QuaternionBasedImuHelper(UP_FORWARD);
    private double[][] mounted; // how the hub sits on the robot
    private double now;
    private int failures; // how many readings fail from now on

    private double heading() {
        return 0.3 + 1.6 * Math.max(0, now - 1);
    }

    /** Upright until 1 second. Then it tips to 8 degrees and comes back down, within half a second. */
    private double leaning() {
        return Math.toRadians(now > 1 && now < 1.5 ? 4 * (1 - Math.cos((now - 1) * 4 * Math.PI)) : 0);
    }

    /** How the hub lies in the room now. The robot leans over a line that is 40 degrees from its front. */
    private double[][] hub() {
        double[][] robot = times(about(2, heading() + 0.7), times(about(1, leaning()), about(2, -0.7)));
        return times(robot, mounted);
    }

    private Quaternion orientation() {
        if (failures-- > 0) return Quaternion.identityQuaternion(); // what the SDK gives after a failed read
        double[][] r = hub();
        double w = Math.sqrt(Math.max(0, 1 + r[0][0] + r[1][1] + r[2][2])) / 2;
        double x = Math.sqrt(Math.max(0, 1 + r[0][0] - r[1][1] - r[2][2])) / 2;
        double y = Math.sqrt(Math.max(0, 1 - r[0][0] + r[1][1] - r[2][2])) / 2;
        double z = Math.sqrt(Math.max(0, 1 - r[0][0] - r[1][1] + r[2][2])) / 2;
        Quaternion raw = new Quaternion((float) w, (float) Math.copySign(x, r[2][1] - r[1][2]),
                (float) Math.copySign(y, r[0][2] - r[2][0]), (float) Math.copySign(z, r[1][0] - r[0][1]), 0);
        return sdk.getRobotOrientationAsQuaternion("test", () -> raw, true);
    }

    private AngularVelocity turning(AngleUnit unit) {
        double time = now, step = 1e-5;
        double[][] here = hub();
        now = time + step;
        double[][] next = hub();
        now = time;
        double[][] turn = times(new double[][] {
            {here[0][0], here[1][0], here[2][0]}, {here[0][1], here[1][1], here[2][1]}, {here[0][2], here[1][2], here[2][2]}
        }, next);
        return sdk.getRobotAngularVelocity(new AngularVelocity(AngleUnit.RADIANS, (float) (turn[2][1] / step),
                (float) (turn[0][2] / step), (float) (turn[1][0] / step), 0), unit);
    }

    private IMU hub(double[][] mounting) {
        mounted = mounting;
        now = 0.5;
        return (IMU) Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[] {IMU.class},
                (proxy, method, arguments) -> {
                    if (method.getName().equals("getRobotAngularVelocity")) return turning((AngleUnit) arguments[0]);
                    if (method.getName().equals("getRobotOrientationAsQuaternion")) return orientation();
                    throw new AssertionError(method.getName());
                });
    }

    private void leansTheSame(double[][] mounting) {
        IMU imu = hub(mounting);
        HubLevel level = new HubLevel(imu, () -> now);
        failures = 2;
        level.reset();
        while (now < 2) {
            now += 0.012;
            assertEquals("at " + now, Math.toDegrees(leaning()), level.lean(), 0.5);
        }
    }

    private void turnsTheSame(double[][] mounting) {
        HubGyro gyro = new HubGyro(hub(mounting));
        double before = heading(), said = gyro.getAsDouble();
        while (now < 12) {
            now += 0.1;
            failures = now > 5 && now < 6 ? 1 : 0;
            double says = gyro.getAsDouble();
            if (now > 5 && now < 6) assertTrue("it made up an answer", Double.isNaN(says));
            else if (now > 1.5) assertEquals("at " + now, heading() - before, says - said, 1e-3);
        }
    }

    /** It also counts on past a half turn, and it says so when it cannot be read. */
    @Test
    public void knowsTheHeadingHoweverTheHubIsMounted() {
        turnsTheSame(FLAT);
        turnsTheSame(about(0, Math.PI / 2));
        turnsTheSame(about(1, -Math.PI / 2));
        turnsTheSame(times(about(0, 0.5), times(about(1, 0.7), about(2, 0.9))));
    }

    @Test
    public void knowsTheLeanHoweverTheHubIsMounted() {
        leansTheSame(FLAT);
        leansTheSame(about(0, Math.PI / 2)); // standing on its side
        leansTheSame(about(1, -Math.PI / 2)); // standing on its end
        leansTheSame(times(about(0, 0.5), times(about(1, 0.7), about(2, 0.9)))); // at an odd angle
    }

    /** A turn about the x, y or z axis. */
    private static double[][] about(int axis, double angle) {
        double c = Math.cos(angle), s = Math.sin(angle);
        return axis == 0 ? new double[][] {{1, 0, 0}, {0, c, -s}, {0, s, c}}
                : axis == 1 ? new double[][] {{c, 0, s}, {0, 1, 0}, {-s, 0, c}}
                : new double[][] {{c, -s, 0}, {s, c, 0}, {0, 0, 1}};
    }

    private static double[][] times(double[][] a, double[][] b) {
        double[][] out = new double[3][3];
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                for (int k = 0; k < 3; k++) out[i][j] += a[i][k] * b[k][j];
            }
        }
        return out;
    }
}
