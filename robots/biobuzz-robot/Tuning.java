package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.OpModeRegistrar;
import io.github.rejatkrishnan.lodestar.ftc.TuningOpModes;

/** Puts the Lodestar tuning programs on the Driver Station. There is nothing to edit here. */
public class Tuning {
    @OpModeRegistrar
    public static void register(OpModeManager manager) {
        TuningOpModes.register(manager, Robot::new);
    }
}
