package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.configuration.LynxConstants;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Set;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;

/**
 * Shows the battery's voltage as each hub measures it at its own plug, and the lowest one since START. Nothing on the robot moves.
 *
 * <p>The Driver Station only shows one number for the whole robot. With two, you see which hub gets too little: then look at the cable, the plug and
 * the switch on the way from the battery to that hub.
 */
@TeleOp(name = "Hub voltage")
public class HubVoltage extends OpMode {
    /** Less than this can't be a real measurement: a hub that gets so little is off. The app says 0 for a hub that doesn't answer. */
    private static final double NOTHING = 1;
    /** Two hubs at one battery measure about the same. */
    private static final double FAR_APART = 1;

    private final List<Hub> hubs = new ArrayList<>();

    private static final class Hub {
        final LynxModule module;
        final String name;
        double volts = Double.NaN, lowest = Double.NaN;

        Hub(LynxModule module, String name) {
            this.module = module;
            this.name = name;
        }

        /** NaN if it doesn't answer. One hub without an answer must not stop the other one's numbers. */
        void measure() {
            volts = Double.NaN;
            try {
                if (module.isNotResponding()) return;
                double now = module.getInputVoltage(VoltageUnit.VOLTS);
                if (now < NOTHING || module.isNotResponding()) return;
                volts = now;
                if (!(lowest <= now)) lowest = now;
            } catch (RuntimeException e) {
                // no answer
            }
        }

        String amps() {
            try {
                return String.format(Locale.US, "%.1f A", module.getCurrent(CurrentUnit.AMPS));
            } catch (RuntimeException e) {
                return "? A";
            }
        }
    }

    @Override
    public void init() {
        for (LynxModule module : hardwareMap.getAll(LynxModule.class)) {
            boolean control = module.isParent() && LynxConstants.isEmbeddedSerialNumber(module.getSerialNumber());
            Set<String> names = hardwareMap.getNamesOf(module);
            hubs.add(new Hub(module, (control ? "CONTROL HUB" : "EXPANSION HUB") + (names.isEmpty() ? "" : " (" + names.iterator().next() + ")")));
        }
    }

    @Override
    public void init_loop() {
        show();
    }

    @Override
    public void start() {
        for (Hub hub : hubs) hub.lowest = Double.NaN;
    }

    @Override
    public void loop() {
        show();
    }

    private void show() {
        double least = Double.NaN, most = Double.NaN;
        for (Hub hub : hubs) {
            hub.measure();
            String lowest = Double.isNaN(hub.lowest) ? "" : String.format(Locale.US, "   lowest %.2f V", hub.lowest);
            if (Double.isNaN(hub.volts)) {
                telemetry.addData(hub.name, "DOESN'T ANSWER%s", lowest);
                continue;
            }
            telemetry.addData(hub.name, "%.2f V%s   draws %s", hub.volts, lowest, hub.amps());
            if (!(least <= hub.volts)) least = hub.volts;
            if (!(most >= hub.volts)) most = hub.volts;
        }
        if (hubs.size() < 2) telemetry.addLine("The app found only " + hubs.size() + " hub. The other one isn't in the robot configuration, or has no power.");
        if (most - least > FAR_APART) telemetry.addLine("The hubs differ. The one with less probably has a bad plug, cable or switch on its way from the battery.");
        telemetry.addLine("Nothing moves. Compare with a multimeter at the battery, while everything is plugged in and switched on.");
    }
}
