package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Launches the 4 balls that are in the robot and the 4 from the corner, from any start that the rules allow. It drives to the opening that is up
 * at the start of a match, on a way that it finds itself, and then does the same as {@link CornerAuto}.
 *
 * <p>Between INIT and START, say with the first gamepad where the robot stands. The Driver Station shows the choice, see {@link #beforeStart}.
 * If the camera sees the HIVE's tags from there, it checks that, and A lets it choose.
 *
 * <p>It keeps off the HIVE's frame and the FLOWERs. With a second webcam that sees the floor, it also goes around other robots, see SEES_ROBOTS in
 * Robot.java. Without one, it only notices a robot once it runs into it, and then goes around.
 *
 * <p>Load all 4 balls behind the closed stop. A partner must not take the corner balls, and must stay out of the way to both launching places.
 */
public abstract class AnywhereAuto extends CornerAuto {

    @Autonomous(name = "ANYWHERE RED", group = "Anywhere", preselectTeleOp = "Drive RED")
    public static class Red extends AnywhereAuto {
        public Red() {
            super(Alliance.RED);
        }
    }

    @Autonomous(name = "ANYWHERE BLUE", group = "Anywhere", preselectTeleOp = "Drive BLUE")
    public static class Blue extends AnywhereAuto {
        public Blue() {
            super(Alliance.BLUE);
        }
    }

    /** When another robot leaves no room for that: 1.5 inches less. */
    private static final Obstacle FRAME_CLOSER = Obstacle.box("HIVE frame", -21, -26.3, 21, 26.3);

    /** The balls in the corner, for red. The way to the first launch goes around them. */
    private static final Obstacle GARDEN = Obstacle.box("GARDEN", 66.5, -70.6, 70.6, -46.5);

    /** So often it tries to get to a place without a camera for robots. */
    private static final int TRIES = 4;
    /** With one, it looks for a way for at most so many seconds, or waits for it to get free. */
    private static final double WAITS = 3.5, WAITS_MORE = 9;

    /** At both ends of the LOADING ZONE, 2 inches of the robot are in it. */
    private static final Pose NEAR_END = Pose.of(-17.9, -62, 0), FAR_END = Pose.of(-52.6, -62, 0);

    final StartSpot spot;
    private boolean begun, keepsOffGarden;
    private int tries, triedBefore;
    private boolean arrived;
    private String said = "";

    protected AnywhereAuto(Alliance alliance) {
        super(alliance);
        spot = new StartSpot(robot, alliance);
    }

    @Override
    protected Pose startPose() {
        return spot.pose();
    }

    /**
     * Finds the way itself, about 6 inches from the HIVE's frame and 3 from everything else where there is room. After a push, it finds a new one.
     * With a second camera that sees the floor, it looks for other robots, and goes around them or waits for them.
     */
    @Override
    protected Command go(Path usual, Pose place) {
        if (place.y < -55) return goPark(place);
        Pose there = alliance.pose(place);
        return either(() -> robot.robotWatchers().isEmpty(), withoutLooking(there), looking(() -> robot.drive.findWayTo(there).safe()));
    }

    @Override
    protected Command goFreely(Pose place) {
        return go(null, place);
    }

    /** At the end, one end of the LOADING ZONE will do as well, if somebody stands in the middle. Without a camera for that, it can't tell. */
    private Command goPark(Pose middle) {
        return either(() -> robot.robotWatchers().isEmpty(), withoutLooking(alliance.pose(middle)), looking(() -> robot.drive.findWayTo(alliance.pose(middle)).safe()
                .orTo(alliance.pose(NEAR_END), 0.3).orTo(alliance.pose(FAR_END), 0.3)));
    }

    /** If it finds no way for a while, it goes 1.5 inches closer to the HIVE's frame. That may open one more way around the other robot. */
    private Command looking(Supplier<Command> way) {
        return run(() -> {
            tries = 0;
            arrived = false;
        }).then(this::avoidMore).then(race(way.get().then(() -> arrived = true), waitSeconds(WAITS)))
                .then(run(() -> tries = 1).then(this::avoidMore).then(way.get().timeout(WAITS_MORE)).onlyIf(() -> !arrived))
                .then(() -> tries = 0);
    }

    private Command withoutLooking(Pose there) {
        Command all = run(() -> tries = 0);
        for (int i = 0; i < TRIES; i++) {
            int now = i;
            all = all.then(run(() -> tries = now).then(this::avoidMore).then(robot.drive.findWayTo(there).timeout(7))
                    .onlyIf(() -> robot.pose().distanceTo(there) > 2 && secondsSinceStart() < 29));
        }
        return all.then(() -> tries = 0);
    }

    @Override
    protected void everyLoop() {
        super.everyLoop();
        if (hive.mayHaveTipped() == keepsOffGarden || tries != triedBefore) avoidMore();
    }

    /** Tells the drive what to stay away from now, besides everything that stands on the field. */
    private void avoidMore() {
        boolean first = !hive.mayHaveTipped();
        if (begun && first == keepsOffGarden && tries == triedBefore) return;
        keepsOffGarden = first;
        begun = true;
        triedBefore = tries;
        List<Obstacle> all = new ArrayList<>();
        if (tries == 0) all.add(FRAME);
        else if (!robot.robotWatchers().isEmpty()) all.add(FRAME_CLOSER);
        if (first) all.add(alliance == Alliance.RED ? GARDEN : GARDEN.rotated());
        robot.drive.avoid(all.toArray(new Obstacle[0]));
    }

    @Override
    protected void beforeStart(Telemetry telemetry) {
        super.beforeStart(telemetry);
        spot.look();
        Pose before = spot.pose();
        if (gamepad1.dpadRightWasPressed()) spot.step(1);
        if (gamepad1.dpadLeftWasPressed()) spot.step(-1);
        if (gamepad1.dpadUpWasPressed()) spot.nextWall();
        if (gamepad1.xWasPressed()) spot.turn();
        if (gamepad1.bWasPressed()) {
            spot.forget();
            said = "";
        }
        if (gamepad1.aWasPressed()) said = spot.askCamera() ? "The camera chose this place. Look if it is right" : "The camera can't tell from here";
        if (spot.pose() != before && spot.pose().distanceTo(before) + Math.abs(spot.pose().heading - before.heading) > 0.01) {
            robot.drive.setPose(spot.pose());
        }
        telemetry.addLine("THE ROBOT STANDS HERE. Is that right?");
        telemetry.addData("Touches", "%s with its %s", spot.wall(), spot.side());
        telemetry.addData("Where", spot.place());
        telemetry.addData("Camera", spot.check());
        if (!said.isEmpty()) telemetry.addLine(said);
        telemetry.addLine("D-pad left/right: along the walls   up: next wall   X: other side of the robot");
        telemetry.addLine("A: the camera chooses   B: after you moved the robot, the camera looks again");
    }
}
