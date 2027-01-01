package org.firstinspires.ftc.teamcode.autos;

import static io.github.rejatkrishnan.lodestar.command.Commands.*;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.path.Path;

/**
 * Works together with a partner that does what CORNER RED or CORNER BLUE does. It leaves the corner balls to the partner.
 *
 * <ol>
 *   <li>The partner launches its first 4, which should tip the HIVE. Then the opening on this robot's side is up.
 *   <li>This robot waits for that until {@link #LAUNCH_AT}, launches its 4 into it, and gets out of the way.
 *   <li>The partner drives past with the 4 from the corner, and launches them into the same opening.
 *   <li>Once the partner is past, this robot takes 4 from the FLOWER at your alliance's wall, if {@link #USE_FLOWER} is on. It
 *       keeps them for driver control. Then it parks at one end of the LOADING ZONE, next to the partner's place in the middle.
 * </ol>
 *
 * <p>With a camera that sees the HIVE, it launches as soon as the HIVE has tipped. Without one, that goes by the time
 * since START. It never sees the partner, and everything else goes by time, so try it with the partner first.
 *
 * <p>It starts exactly where {@link OtherSideAuto} starts.
 */
public abstract class PartnerAuto extends CornerAuto {

    // ---- Numbers to agree on with your partner. They fit one that runs this version of CORNER --------------------------------------------------------------------

    /** Seconds after START when it launches. The partner's first 4 must have tipped the HIVE by then. */
    private static final double LAUNCH_AT = 7;
    /** Then it leaves the launching place, even with balls left. The partner needs the place next. */
    private static final double LEAVE_AT = 11.5;
    /** The partner has driven past the FLOWER at your alliance's wall, and is at the launching place. */
    private static final double PARTNER_IS_PAST = 14;

    // ---- The new piece for the FLOWER -----------------------------------------------------------------------------

    /** Leave this off until the piece is on the robot. Without it, the robot only launches and parks. */
    private static final boolean USE_FLOWER = false;
    /** Inches between the front of the robot and the FLOWER. */
    private static final double FLOWER_GAP = 0.3;
    /** It leaves the FLOWER at this time, so that it is parked before the partner comes to park. */
    private static final double LEAVE_FLOWER_AT = 22;

    /** The robot stands in front of the FLOWER with its intake toward it. TODO: put the new piece's movements here. */
    private Command takeFromFlower() {
        return waitSeconds(2);
    }

    // ---------------------------------------------------------------------------------------------------------------

    private static final double FLOWER_X = 23.4, FLOWER_FRONT = -65;

    @Autonomous(name = "PARTNER RED", group = "Partner", preselectTeleOp = "Drive RED")
    public static class Red extends PartnerAuto {
        public Red() {
            super(Alliance.RED);
        }
    }

    @Autonomous(name = "PARTNER BLUE", group = "Partner", preselectTeleOp = "Drive BLUE")
    public static class Blue extends PartnerAuto {
        public Blue() {
            super(Alliance.BLUE);
        }
    }

    private PartnerAuto(Alliance alliance) {
        super(alliance, true);
    }

    /** As soon as the camera sees that the opening here is up, or at LAUNCH_AT. */
    private boolean mayLaunch() {
        return hive.looksTipped() || secondsSinceStart() > LAUNCH_AT;
    }

    @Override
    protected double stopLaunchingAt() {
        return LEAVE_AT;
    }

    @Override
    protected Command[] route() {
        Pose start = otherStart(), spot = secondSpot();
        // The empty corner at the far wall for RED. The partner's way does not go there.
        Pose aside = Pose.of(-61.5, -59, 0);
        // The end of the LOADING ZONE that the partner does not cross. 2 inches of the robot are in the zone.
        Pose park = Pose.of(-17.9, -62, 0);

        // Both go around the FLOWER at the far wall.
        Path toSpot = Path.from(start).curveTo(spot.x + 3, start.y, spot.x + 1, -26).keepHeading().lineTo(spot).keepHeading().build();
        Path toAside = Path.from(spot).curveTo(spot.x + 2, -46, aside.x, aside.y).keepHeading().build();

        Command last;
        if (USE_FLOWER) {
            Pose flower = Pose.of(FLOWER_X, FLOWER_FRONT + FLOWER_GAP + 8, -90);
            Path toFlower = Path.from(aside).lineTo(-10, -60).keepHeading()
                    .curveTo(FLOWER_X, -52, FLOWER_X, flower.y).turnTo(-90).build();
            Path back = Path.from(flower).lineTo(FLOWER_X - 6, -50).keepHeading()
                    .lineTo(park).build();
            last = sequence(driveFor(toFlower), takeFromFlower().until(() -> secondsSinceStart() > LEAVE_FLOWER_AT), driveFor(back));
        } else {
            last = driveFor(Path.from(aside).lineTo(park).build());
        }
        return new Command[] {
                sequence(flywheelFirst(), driveFor(toSpot), waitUntil(this::mayLaunch), launchPreloads(spot)),
                sequence(driveFor(toAside), waitUntil(() -> secondsSinceStart() > PARTNER_IS_PAST), last)};
    }
}
