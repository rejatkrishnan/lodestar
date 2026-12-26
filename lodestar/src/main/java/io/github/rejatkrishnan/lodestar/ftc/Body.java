package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import io.github.rejatkrishnan.lodestar.LodestarRobot;
import io.github.rejatkrishnan.lodestar.WarmUp;
import io.github.rejatkrishnan.lodestar.dashboard.Dashboard;
import io.github.rejatkrishnan.lodestar.hardware.RobotHardware;

/** What a program on a robot drives: the robot itself. In a {@link DryRun}, it is a simulated one. */
class Body {
    private final OpMode opMode;
    private FtcHardware hubs;

    Body(OpMode opMode) {
        this.opMode = opMode;
    }

    /** The one for this program. It gets the robot itself, unless its {@code hardwareMap} is only a pretended one. */
    static Body of(OpMode opMode) {
        Dashboard.offer(DryRun.get());
        Body simulated = DryRun.bodyOf(opMode);
        return simulated != null ? simulated : new Body(opMode);
    }

    /** What the page and the log call the program. */
    String title(String itsName) {
        return itsName;
    }

    RobotHardware hardware(LodestarRobot robot) {
        return hubs = new FtcHardware(opMode.hardwareMap);
    }

    /** The robot has found its hardware, and does not know yet where it is. */
    void connected(LodestarRobot robot) {}

    /** The robot is ready for its first loop. From now on, somebody looks after it whenever the program is busy with something else. */
    void begin(LodestarRobot robot) {
        WarmUp.begin();
        Guard.watch(robot, opMode);
    }

    /** Called in each loop before START. */
    void beforeStart(LodestarRobot robot) {
        hubs.practise();
    }

    /** Returns when it is time for the next loop. */
    void next() {}
}
