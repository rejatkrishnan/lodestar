package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import io.github.rejatkrishnan.lodestar.dashboard.Live;
import io.github.rejatkrishnan.lodestar.ftc.LodestarTeleOp;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;

/**
 * Checks one mechanism at a time. The robot does not drive, and nothing moves until you press a button.
 */
@TeleOp(name = "Mechanism check", group = "Corner")
public class MechanismCheck extends LodestarTeleOp {
    @Live(min = 0, max = Robot.MOST_RPM, note = "Flywheel speed")
    public double rpm = Robot.LAUNCH_RPM;

    private static final String[] SERVOS = {"pushServo", "servoGate"};
    private final double[] place = {Robot.PUSHER_DOWN, Robot.STOP_HOLDS}; // where the search starts
    private final boolean[] sent = new boolean[2];
    private int chosen;
    private final Robot robot = use(new Robot());

    @Override
    protected void bindings() {
        when(() -> gamepad1.a).onPress(sequence(run(robot::readyToCollect), waitUntil(() -> robot.pusher.restsAtA() && robot.ballStop.restsAtA()),
                run(robot.pusher::toB), waitSeconds(0.5), run(robot.pusher::toA)));
        when(() -> gamepad1.b).onPress(() -> {
            robot.ballStop.toA(); // the pusher waits until the stop is closed
            robot.pusher.toB();
        }).onRelease(run(robot.pusher::toA));
        when(() -> gamepad1.back).onPress(() -> chosen = 1 - chosen);
        when(() -> gamepad1.dpad_right).onPress(() -> step(0.02));
        when(() -> gamepad1.dpad_left).onPress(() -> step(-0.02));
        when(() -> gamepad1.right_trigger > 0.5).onPress(() -> {
            sent[chosen] = true;
            move();
        });
        when(() -> gamepad1.right_bumper).whileHeld(robot.intake.in());
        when(() -> gamepad1.left_bumper).whileHeld(robot.intake.out());
        when(() -> gamepad1.y).toggle(robot.spinLauncher(() -> rpm));
        when(() -> gamepad1.x).whileHeld(robot.spinLauncher(() -> 600));
        when(() -> gamepad1.dpad_up).onPress(() -> rpm += 100);
        when(() -> gamepad1.dpad_down).onPress(() -> rpm -= 100);
    }

    /** Changes the number. The servo follows once the right trigger has sent it to a first place. */
    private void step(double change) {
        place[chosen] = Math.max(0, Math.min(1, place[chosen] + change));
        if (sent[chosen]) move();
    }

    private void move() {
        (chosen == 0 ? robot.pusher : robot.ballStop).moveTo(place[chosen]);
    }

    @Override
    protected void everyLoop() {
        rpm = Math.max(0, Math.min(Robot.MOST_RPM, rpm));
    }

    @Override
    protected void show(Telemetry telemetry) {
        telemetry.addLine("PUSHER   A: push once   hold B: stay up");
        telemetry.addLine("FIND A SERVO'S POSITION   back/share: which one   D-pad left/right: 0.02   right trigger: go there");
        telemetry.addLine("INTAKE   hold right bumper: in   left: out");
        telemetry.addLine("FLYWHEEL   Y: on or off   D-pad up/down: 100 RPM   hold X: slow");
        telemetry.addData("Speed wanted", "%.0f RPM (most %.0f)", rpm, Robot.MOST_RPM);
        telemetry.addData("Speed now", "%.0f RPM %s", robot.launcher.rpm(),
                robot.launcherReady() ? "READY" : robot.launcherStuck() ? "STUCK OR TOO SLOW, power is off" : "");
        for (int i = 0; i < 2; i++) {
            telemetry.addData((i == chosen ? "> " : "") + SERVOS[i], "%.2f %s, %s", place[i],
                    sent[i] ? "sent" : "not sent yet", signal(SERVOS[i]));
        }
    }

    /** Where the hub sends a servo's signal, to compare with where the cable is plugged in. */
    private String signal(String name) {
        Servo servo = hardwareMap.tryGet(Servo.class, name);
        if (servo == null) return "NOT IN THE CONFIGURATION AS A SERVO";
        boolean on = servo instanceof PwmControl && ((PwmControl) servo).isPwmEnabled();
        return "servo port " + servo.getPortNumber() + " on " + servo.getController().getConnectionInfo()
                + ", signal " + (on ? "ON" : "OFF");
    }
}
