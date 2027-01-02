package io.github.rejatkrishnan.lodestar;

import io.github.rejatkrishnan.lodestar.hardware.OdometryPod;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.HashMap;
import java.util.Map;

/**
 * A robot with plain wheels for the tests. The usual one has four motors, and omni wheels in front, so it turns around the middle between its
 * back wheels.
 */
public class PlainRobot extends LodestarRobot {
    /** So many inches that is in front of the middle of the robot. */
    public static final double AXLE = -5.5;

    public static final double LENGTH = 17, WIDTH = 15;

    /** How it may be built. */
    public enum Kind {
        /** Four motors, and omni wheels in front. */
        FOUR_MOTORS,
        /** Two motors at the back. The omni wheels in front only roll along, as with most starter kits. */
        STARTER,
        /** Two motors with belts to all wheels, and omni wheels in front. */
        BELTS,
        /** Two motors in front. The omni wheels at the back only roll along. */
        FRONT_DRIVE,
        /** Four motors, and four rubber wheels. */
        RUBBER;

        public boolean hasTwoMotors() {
            return this != FOUR_MOTORS && this != RUBBER;
        }

        /** About so many inches in front of its middle it turns around. */
        public double axle() {
            return this == RUBBER ? 0 : this == FRONT_DRIVE ? -AXLE : AXLE;
        }
    }

    /** How it may know where it is. */
    public enum Sees { PINPOINT, THREE_WHEELS, OTOS, ENCODERS }

    private static final Map<String, RobotCalibration> TUNED = new HashMap<>();

    public PlainRobot() {
        this(Kind.FOUR_MOTORS, Sees.PINPOINT, false);
    }

    /** @param large says how large it is, so that it can find ways and turn beside walls */
    public PlainRobot(Kind kind, Sees sees, boolean large) {
        if (kind.hasTwoMotors()) tank("left", "right");
        else tank("fl", "fr", "bl", "br");
        if (kind != Kind.RUBBER) axleAt(kind.axle());
        else if (sees == Sees.PINPOINT) odometryWheelsAt(3.2, -4.1); // nobody knows exactly where four rubber wheels turn it around
        if (sees == Sees.PINPOINT) pinpoint("pinpoint", OdometryPod.GOBILDA_4_BAR);
        else if (sees == Sees.THREE_WHEELS) threeWheels("l", "r", "s", OdometryPod.GOBILDA_4_BAR);
        else if (sees == Sees.OTOS) otos("sensor_otos");
        else driveEncoders();
        if (large) size(LENGTH, WIDTH);
        game(new Biobuzz());
        hideDashboard();
    }

    /** What the simulator has to know about the usual one. */
    public static SimConfig config() {
        return config(Kind.FOUR_MOTORS);
    }

    public static SimConfig config(Kind kind) {
        SimConfig c = new SimConfig();
        c.plainWheels = true;
        c.halfWheelbase = -AXLE * 0.0254;
        boolean front = kind == Kind.FRONT_DRIVE;
        if (kind != Kind.RUBBER) c.omni[front ? 2 : 0] = c.omni[front ? 3 : 1] = true;
        if (front) c.free[2] = c.free[3] = true;
        if (kind == Kind.STARTER) c.free[0] = c.free[1] = true;
        return c;
    }

    /** What the auto-tuner finds for the usual one. */
    public static RobotCalibration tunedOnce() {
        return tunedOnce(Kind.FOUR_MOTORS, Sees.PINPOINT);
    }

    public static synchronized RobotCalibration tunedOnce(Kind kind, Sees sees) {
        RobotCalibration tuned = TUNED.get(kind + " " + sees);
        if (tuned == null) {
            tuned = TestRobot.tune(new PlainRobot(kind, sees, false), new SimHardware(config(kind), 1)).result();
            TUNED.put(kind + " " + sees, tuned);
        }
        return tuned;
    }
}
