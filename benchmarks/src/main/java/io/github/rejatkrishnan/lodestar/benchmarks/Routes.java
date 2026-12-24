package io.github.rejatkrishnan.lodestar.benchmarks;

import io.github.rejatkrishnan.lodestar.geometry.Pose;
import java.util.Arrays;
import java.util.List;
import org.firstinspires.ftc.teamcode.race.Route;

/** The nine routes that both libraries drive. The first four are from a BIOBUZZ autonomous. */
final class Routes {
    private Routes() {}

    static List<Route> all() {
        return Arrays.asList(
                // Off the wall to the launching spot, 18 inches.
                Route.of("Start to launch", Pose.of(61.6, -12.75, 180), 180, new double[] {44, -12.75}),
                // Around the HIVE frame, 107 inches with a quarter turn.
                Route.biobuzz(),
                // Back to the far launching spot, 45 inches with a quarter turn.
                Route.of("Loading zone to launch", Pose.of(-35, -57, -90), 0, new double[] {-44, -36, -44, -12.75}),
                // Into the loading zone at the end of AUTO, 45 inches.
                Route.of("Launch to park", Pose.of(-44, -12.75, 0), -90, new double[] {-44, -36, -35, -57}),
                Route.of("Straight", Pose.of(-24, 0, 0), 0, new double[] {24, 0}),
                Route.of("Sideways", Pose.of(0, -24, 0), 0, new double[] {0, 24}),
                // 96 inches, facing one way.
                Route.of("S-curve", Pose.of(-40, -20, 0), 0, new double[] {0, -20, 0, 20, 40, 20}),
                Route.tightCurve(),
                // 96 inches while turning half way around.
                Route.of("S-curve, turning", Pose.of(-40, -20, 0), 179.9, new double[] {0, -20, 0, 20, 40, 20}));
    }
}
