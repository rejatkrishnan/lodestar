package io.github.rejatkrishnan.lodestar;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.geometry.Twist;
import io.github.rejatkrishnan.lodestar.path.Path;
import io.github.rejatkrishnan.lodestar.path.PathSample;
import io.github.rejatkrishnan.lodestar.sim.SimConfig;
import io.github.rejatkrishnan.lodestar.sim.SimHardware;
import java.util.Random;
import org.junit.Test;

/** Other robots shove. A robot has to be back on its path soon after that, without swinging around it, and must not learn nonsense. */
public class ShovedTest {
    private static final Pose START = Pose.of(48, -48, 90);
    private static final Path STRAIGHT = Path.from(START).lineTo(48, 20).build();
    private static final Path CURVE = Path.from(START).curveTo(48, 0, 0, 0).curveTo(-40, 0, -40, 40).build();
    private static final int DAYS = 12;

    // Averages of all days
    private double lost; // seconds that a shove costs
    private double beyond; // how far the robot swings to the other side of the path on its way back, in inches
    private double learned; // seconds that its motors seem to react later after the shove
    private double wrong; // by how many in/s it is wrong about its speed three loops later

    /** @param late how many seconds later than usual the motors react */
    private void shove(Path path, double late) {
        lost = beyond = learned = wrong = 0;
        for (int day = 1; day <= DAYS; day++) {
            double free = drive(path, late, day, 0);
            lost += (drive(path, late, day, day % 2 == 0 ? 1 : -1) - free) / DAYS;
        }
        System.out.printf("A shove costs %.3f s and %.2f in beyond the path; motors seem %.1f ms later, speed wrong by %.1f in/s%n",
                lost, beyond, 1000 * learned, wrong);
    }

    /**
     * @param side from which side another robot comes: 1, -1 or 0 for none
     * @return how many seconds the robot was under way
     */
    private double drive(Path path, double late, int day, int side) {
        Random random = new Random(day);
        SimConfig config = new SimConfig();
        config.commandDelay += late;
        SimHardware hardware = new SimHardware(config, day);
        hardware.saveCalibration(TestRobot.tunedOnce());
        hardware.place(START);
        TestRobot robot = new TestRobot(false, false);
        robot.connect(hardware);
        robot.drive.setPose(START);
        Command follow = robot.drive.follow(path);
        robot.run(follow);

        double began = hardware.sim.seconds(), took = 0, along = 0, reacted = 0, most = 0;
        PathSample near = new PathSample();
        int since = -1;
        while (took == 0 || hardware.sim.seconds() < began + took + 0.5) {
            robot.loop();
            hardware.advance(0.007 + 0.008 * random.nextDouble());
            assertTrue("took too long", hardware.sim.seconds() < began + 5);
            Pose at = hardware.sim.truePose();
            along = path.closest(at.x, at.y, along, near);
            if (since >= 0 && ++since == 3) {
                Twist seems = robot.drive.velocity(), is = hardware.sim.trueVelocity();
                wrong += Math.hypot(seems.vx - is.vx, seems.vy - is.vy) / DAYS;
            }
            if (side != 0 && since < 0 && along > 0.4 * path.length()) {
                reacted = robot.drive.follower().reactionTime();
                hardware.sim.bump(-25 * side * near.ty, 25 * side * near.tx, 0.6 * side);
                since = 0;
            }
            double left = (at.y - near.y) * near.tx - (at.x - near.x) * near.ty;
            if (since >= 0 && along < path.length() - 0.5) most = Math.max(most, -side * left);
            if (took == 0 && !robot.scheduler().isRunning(follow)) took = hardware.sim.seconds() - began;
        }
        assertEquals(0, hardware.sim.truePose().distanceTo(path.end()), 0.5);
        beyond += most / DAYS;
        if (side != 0) learned += (robot.drive.follower().reactionTime() - reacted) / DAYS;
        return took;
    }

    @Test
    public void isSoonBackOnItsPath() {
        shove(STRAIGHT, 0);
        assertTrue("lost " + lost + " s", lost < 0.115);
        assertTrue("swung " + beyond + " in beyond the path", beyond < 0.08);
    }

    /** Whoever comes back at full speed and then finds out that its motors brake late swings to the other side. */
    @Test
    public void doesNotSwingWhenItsMotorsReactLate() {
        shove(STRAIGHT, 0.035);
        assertTrue("lost " + lost + " s", lost < 0.14);
        assertTrue("swung " + beyond + " in beyond the path", beyond < 0.35);
    }

    /** A robot learns while it drives how late its motors react. A shove is no push of its motors, so it says nothing about them. */
    @Test
    public void doesNotBlameItsMotorsForAShove() {
        shove(CURVE, 0);
        assertTrue("motors seem " + learned + " s later", learned < 0.007);
        assertTrue("three loops later, it is wrong about its speed by " + wrong + " in/s", wrong < 8);
        assertTrue("lost " + lost + " s", lost < 0.13);
    }
}
