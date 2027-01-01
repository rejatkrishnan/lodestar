package org.firstinspires.ftc.teamcode;

import io.github.rejatkrishnan.lodestar.hardware.Devices;
import io.github.rejatkrishnan.lodestar.hardware.ServoIO;
import io.github.rejatkrishnan.lodestar.mechanism.Mechanism;
import java.util.Locale;
import java.util.function.DoubleSupplier;

/**
 * A servo with two places, A and B. While its places are unknown, or while the robot configuration does not have it, it
 * is skipped and everything else goes on working.
 *
 * <p>Two of these that can hit each other take turns: see {@link #takesTurnsWith}.
 */
public class TwoPlaceServo extends Mechanism {
    private final String servoName;
    private final double a, b;
    private ServoIO servo;
    private double sent = Double.NaN, wanted = Double.NaN;
    private double moving; // seconds until the last move is certainly over
    private DoubleSupplier moveTime = () -> 0;
    private TwoPlaceServo gate; // the one this has to take turns with
    private boolean led; // the other one of the pair decides when this moves

    /** Places from 0 to 1. Below 0 means that nobody has measured it yet. */
    public TwoPlaceServo(String servoName, double a, double b) {
        super(servoName);
        this.servoName = servoName;
        this.a = a;
        this.b = b;
    }

    @Override
    protected void connect(Devices devices) {
        sent = wanted = Double.NaN;
        moving = 0;
        try {
            servo = devices.servo(servoName);
        } catch (IllegalArgumentException e) {
            servo = null; // not in the robot configuration
        }
    }

    public boolean isConnected() {
        return servo != null;
    }

    public boolean works() {
        return servo != null && a >= 0 && b >= 0;
    }

    public void toA() {
        if (works()) moveTo(a);
    }

    public void toB() {
        if (works()) moveTo(b);
    }

    /** For finding its places. */
    public void moveTo(double position) {
        if (servo == null) return;
        wanted = Math.max(0, Math.min(1, position));
    }

    /**
     * Makes sure that this servo and the gate never move at the same time, whatever the rest of the code asks for. This one
     * leaves A only when the gate stands where it should and has finished moving. The gate moves only while this one is at
     * A and has finished moving. A request that has to wait is carried out as soon as it is allowed. After INIT nobody knows
     * where the servos are, so this one goes to A first, and then the gate.
     *
     * @param moveTime seconds this servo needs from B to A, at most
     * @param gateTime seconds the gate needs from one place to the other, at most
     */
    public TwoPlaceServo takesTurnsWith(TwoPlaceServo gate, DoubleSupplier moveTime, DoubleSupplier gateTime) {
        this.gate = gate;
        this.moveTime = moveTime;
        gate.moveTime = gateTime;
        gate.led = true;
        return this;
    }

    /** For a program that never moves the gate: from now on this one moves without waiting for it, and the gate isn't moved at all, whoever asks. */
    public void leavesGateAlone() {
        gate = null;
    }

    @Override
    protected void update(double dt) {
        if (led) return;
        moving = Math.max(0, moving - dt);
        if (gate == null) {
            if (!Double.isNaN(wanted) && wanted != sent) send(wanted);
            return;
        }
        gate.moving = Math.max(0, gate.moving - dt);
        if (Double.isNaN(wanted) && Double.isNaN(gate.wanted)) return; // nothing moves until something is asked for
        if (Double.isNaN(sent)) {
            send(a);
        } else if (!isAtA()) {
            if (!Double.isNaN(wanted) && wanted != sent) send(wanted);
        } else {
            double gateTo = Double.isNaN(gate.wanted) ? gate.a : gate.wanted;
            if (gateTo != gate.sent) {
                if (moving <= 0) gate.send(gateTo);
            } else if (!Double.isNaN(wanted) && wanted != sent && gate.moving <= 0) {
                send(wanted);
            }
        }
    }

    private void send(double position) {
        // A longer way takes longer. The first way is unknown, and long for a gate with two places close together.
        double part = Double.isNaN(sent) ? led ? 3 : 1.5 : Math.max(1, Math.min(3, Math.abs(position - sent) / Math.abs(b - a)));
        sent = position;
        moving = servo == null ? 0 : moveTime.getAsDouble() * part;
        if (servo != null) servo.setPosition(sent);
    }

    /** Sent to A or beyond it, or for the gate: close to A. */
    private boolean isAtA() {
        return led ? Math.abs(sent - a) < 0.45 * Math.abs(b - a) : (sent - a) * (b - a) <= 1e-6;
    }

    /** True when it is at A, has had the time to get there, and is not asked to go anywhere else. */
    public boolean restsAtA() {
        return servo == null || isAtA() && moving <= 0 && wanted == sent;
    }

    /** True when it has had the time to get to the place asked for last. */
    public boolean rests() {
        return servo == null || moving <= 0 && wanted == sent;
    }

    /** True once it was sent to the place asked for last. */
    public boolean isSent() {
        return servo == null || wanted == sent;
    }

    @Override
    public String status() {
        if (servo == null) return "NOT IN THE CONFIGURATION AS A SERVO, so it is skipped";
        if (Double.isNaN(sent)) return works() ? "not moved yet" : "places unknown, so it is skipped";
        return String.format(Locale.US, "%.2f", sent);
    }
}
