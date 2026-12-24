package org.firstinspires.ftc.teamcode.race;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import java.util.Collections;
import java.util.Map;

/** Four mecanum wheels, mixed and sent just as Pedro Pathing's own Mecanum class does it. */
public final class PedroWheels implements Drivetrain {
    /** Where the numbers go. */
    public interface Motors {
        /**
         * @param powers front left, front right, back left, back right, from -1 to 1
         * @param brakes whether a motor brakes at zero. If not, it rolls on.
         */
        void set(double[] powers, boolean brakes);
    }

    /** Pedro Pathing does not send a change that is smaller than this. */
    private static final double SMALLEST_CHANGE = 0.01;

    private final Motors motors;
    private final double[] sent = new double[4];
    private boolean brakes;

    public PedroWheels(Motors motors) {
        this.motors = motors;
        motors.set(sent, false);
    }

    private static double[] mix(DrivePowers p) {
        double f = p.forward(), s = p.strafe(), t = p.turn();
        return new double[] {f - s - t, f + s + t, f + s - t, f - s + t};
    }

    @Override
    public void drive(DrivePowers powers, boolean manual) {
        double[] w = mix(powers);
        double most = 1;
        for (double each : w) most = Math.max(most, Math.abs(each));
        for (int i = 0; i < 4; i++) w[i] /= most;
        send(w, manual);
    }

    private void send(double[] powers, boolean brakesNow) {
        boolean change = brakesNow != brakes;
        brakes = brakesNow;
        for (int i = 0; i < 4; i++) {
            double p = powers[i];
            if (Double.isNaN(p) || Math.abs(p - sent[i]) < SMALLEST_CHANGE && Math.signum(p) == Math.signum(sent[i])) continue;
            sent[i] = p;
            change = true;
        }
        if (change) motors.set(sent, brakes);
    }

    /** How much of {@code delta} fits on top before a wheel is at full power. */
    @Override
    public double maxScaling(DrivePowers current, DrivePowers delta) {
        double most = 1;
        double[] now = mix(current), more = mix(delta);
        for (int i = 0; i < 4; i++) {
            if (Math.abs(more[i]) < 1e-9) continue;
            double up = (1 - now[i]) / more[i], down = (-1 - now[i]) / more[i];
            if (up >= 0) most = Math.min(most, up);
            if (down >= 0) most = Math.min(most, down);
        }
        return most;
    }

    @Override
    public double interpolateVelocity(double ahead, double sideways, double angle) {
        return 1 / (Math.abs(Math.cos(angle)) / ahead + Math.abs(Math.sin(angle)) / sideways);
    }

    @Override
    public void stop() {
        stop(true);
    }

    @Override
    public void stop(boolean brake) {
        send(new double[4], brake);
    }

    @Override
    public Map<String, Object> debug() {
        return Collections.emptyMap();
    }
}
