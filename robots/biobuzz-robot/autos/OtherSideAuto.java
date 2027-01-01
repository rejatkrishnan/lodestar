package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import io.github.rejatkrishnan.lodestar.Alliance;

/**
 * The same as {@link CornerAuto}, from the other wall: the far wall for RED, the audience wall for BLUE. The HIVE's opening on
 * that side is down at first. So the robot drives around the HIVE before it launches, and then does everything as in
 * CORNER RED and CORNER BLUE.
 *
 * <p>Put the back of the robot flat against the wall. Its side toward your alliance's wall belongs on the second seam between
 * the tiles, counted from the middle of the field. Load all 4 balls behind the closed stop.
 *
 * <p>It uses the same launching places and the same corner as CORNER RED and CORNER BLUE, so a partner cannot run those at
 * the same time.
 */
public abstract class OtherSideAuto extends CornerAuto {

    @Autonomous(name = "OTHER SIDE RED", group = "Other side", preselectTeleOp = "Drive RED")
    public static class Red extends OtherSideAuto {
        public Red() {
            super(Alliance.RED);
        }
    }

    @Autonomous(name = "OTHER SIDE BLUE", group = "Other side", preselectTeleOp = "Drive BLUE")
    public static class Blue extends OtherSideAuto {
        public Blue() {
            super(Alliance.BLUE);
        }
    }

    private OtherSideAuto(Alliance alliance) {
        super(alliance, true);
    }
}
