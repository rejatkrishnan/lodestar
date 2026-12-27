package io.github.rejatkrishnan.lodestar.sim;

import io.github.rejatkrishnan.lodestar.Alliance;
import io.github.rejatkrishnan.lodestar.command.Command;
import io.github.rejatkrishnan.lodestar.geometry.Pose;
import io.github.rejatkrishnan.lodestar.plan.Obstacle;
import io.github.rejatkrishnan.lodestar.season.Biobuzz;
import io.github.rejatkrishnan.lodestar.season.BiobuzzAuto;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/**
 * A simulated BIOBUZZ autonomous for one alliance: POLLEN to pick up, a HIVE that tips under its load, shots
 * that miss, and the score. It stands in for the robot's intake and launcher.
 *
 * <p>How balls bounce and roll is not simulated. A shot goes in or it does not, by chance.
 */
public final class SimBiobuzz implements BiobuzzAuto.Mechanisms {
    /** What the robot can really do, which its code may have wrong. */
    public double accuracy = 0.85, secondsPerBall = 0.35, aimSeconds = 0.3;
    /** Seconds the HIVE takes to swing over. */
    public double swing = 1.8;
    /** Chance that the intake loses a ball it should have picked up. */
    public double fumble = 0.05;
    /** The robot counts its balls with sensors. */
    public boolean counts;

    public int held = 4, launched, wentIn, tips, wrongSide, mostHeld = 4;
    private int load = 5;
    private double swingUntil = -1;
    private final List<double[]> floor = new ArrayList<>();
    private final int[] flower = {4, 4};
    private final SimHardware world;
    private final Alliance alliance;
    private final double length, width, began;
    private final Random random;
    private final List<double[]> flying = new ArrayList<>(); // time, first side or not, partner's or not

    public SimBiobuzz(SimHardware world, Alliance alliance, double length, double width, long seed) {
        this.world = world;
        this.alliance = alliance;
        this.length = length;
        this.width = width;
        this.random = new Random(seed * 0x9E3779B97F4A7C15L); // seeds next to each other begin with almost the same numbers otherwise
        this.began = world.sim.seconds();
        for (int i = 0; i < 4; i++) floor.add(new double[] {69.2, -69.2 + 2.8 * i});
        lean();
    }

    /** Takes balls away, as a partner that got there first would. 0 is the GARDEN, then the two FLOWERs. */
    public void empty(int source) {
        if (source == 0) floor.clear();
        else flower[source - 1] = 0;
    }

    private double now() {
        return world.sim.seconds() - began;
    }

    /** The robot's place as if it were red. */
    private Pose me() {
        Pose p = world.sim.truePose();
        return alliance == Alliance.RED ? p : p.rotated();
    }

    private void lean() {
        if (world.field == null) return;
        boolean tipped = tips % 2 == 1;
        Biobuzz.lean(world.field, alliance == Alliance.RED && tipped, alliance == Alliance.BLUE && tipped);
    }

    /** Moves the balls and the HIVE. Call it on every loop. */
    public void advance() {
        double t = now();
        for (int i = flying.size() - 1; i >= 0; i--) {
            double[] b = flying.get(i);
            if (b[0] > t) continue;
            flying.remove(i);
            boolean up = (b[1] > 0) == (tips % 2 == 0);
            if (!up || swingUntil > 0) continue;
            if (random.nextDouble() > b[2]) continue;
            wentIn++;
            if (++load >= 8) swingUntil = t + swing;
        }
        if (swingUntil > 0 && t >= swingUntil) {
            swingUntil = -1;
            load = 0;
            tips++;
            lean();
        }
    }

    /** The partner launches balls into one side. */
    public void partnerLaunches(boolean firstSide, int balls, double itsAccuracy) {
        for (int i = 0; i < balls; i++) flying.add(new double[] {now() + 0.5 + 0.3 * i, firstSide ? 1 : 0, itsAccuracy});
    }

    @Override
    public int held() {
        return counts ? held : -1;
    }

    @Override
    public Command collect() {
        return new Command() {
            private double ready;

            @Override
            protected void run() {
                if (elapsed() < ready || held >= 4) return;
                Pose p = me();
                double c = Math.cos(p.heading), s = Math.sin(p.heading);
                for (int i = 0; i < floor.size(); i++) {
                    double dx = floor.get(i)[0] - p.x, dy = floor.get(i)[1] - p.y;
                    double ahead = dx * c + dy * s, left = -dx * s + dy * c;
                    if (ahead < length / 2 - 3 || ahead > length / 2 + 2 || Math.abs(left) > width / 2 - 0.5) continue;
                    ready = elapsed() + 0.12;
                    floor.remove(i);
                    take();
                    return;
                }
                double[][] at = {{23.4, -68}, {-68, -23.4}};
                for (int i = 0; i < 2; i++) {
                    double dx = at[i][0] - p.x, dy = at[i][1] - p.y;
                    double ahead = dx * c + dy * s, left = -dx * s + dy * c;
                    if (flower[i] == 0 || ahead > length / 2 + 5.5 || ahead < 0 || Math.abs(left) > 2.5) continue;
                    ready = elapsed() + 0.25;
                    flower[i]--;
                    take();
                    return;
                }
            }
        }.named("collect");
    }

    private void take() {
        if (random.nextDouble() < fumble) return;
        held++;
        mostHeld = Math.max(mostHeld, held);
    }

    @Override
    public Command launch(int balls) {
        return new Command() {
            private int gone;

            @Override
            protected void run() {
                if (elapsed() < aimSeconds + gone * secondsPerBall || gone >= balls) return;
                gone++;
                if (held == 0) return;
                held--;
                launched++;
                Pose p = me();
                boolean first = p.x > 0;
                if (first != (tips % 2 == 0)) wrongSide++;
                double aim = Math.atan2(-12.75 - p.y, (first ? 16.46 : -16.46) - p.x);
                double off = Math.abs(Math.toDegrees(Math.atan2(Math.sin(aim - p.heading), Math.cos(aim - p.heading))));
                flying.add(new double[] {now() + 0.5, first ? 1 : 0, off < 4 ? accuracy : 0.1});
            }

            @Override
            protected boolean isDone() {
                return gone >= balls;
            }
        }.named("launch " + balls);
    }

    /** Points for the robot's own LEAVE and PARK, if autonomous ended now. */
    public int movement() {
        Pose p = me();
        boolean parked = Obstacle.box("LOADING ZONE", -46.6, -70.7, -23.9, -59.1).touches(p, length, width, 0);
        double reachX = (Math.abs(Math.cos(p.heading)) * length + Math.abs(Math.sin(p.heading)) * width) / 2;
        double reachY = (Math.abs(Math.sin(p.heading)) * length + Math.abs(Math.cos(p.heading)) * width) / 2;
        boolean left = Math.abs(p.x) + reachX < 70.3 && Math.abs(p.y) + reachY < 70.3;
        return (parked ? 5 : 0) + (left ? 3 : 0);
    }
}
