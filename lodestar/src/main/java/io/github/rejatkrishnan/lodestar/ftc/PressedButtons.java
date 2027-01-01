package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.robotcore.hardware.Gamepad;
import io.github.rejatkrishnan.lodestar.LodestarRobot;

/** Notices which buttons of the two gamepads are pressed, for the log of the run. */
final class PressedButtons {
    /** A trigger is pressed from here on, and until it is back at the other one. */
    private static final double PRESSED = 0.3, RELEASED = 0.2;

    /** In the order of {@link #of}. */
    private static final String[] NAMES = {
        "A", "B", "X", "Y", "left bumper", "right bumper", "left trigger", "right trigger", "dpad up", "dpad down", "dpad left", "dpad right",
        "left stick button", "right stick button", "back", "start", "guide", "touchpad"
    };

    private int first, second; // one bit for each button

    /** Call it in each loop. */
    void look(LodestarRobot robot, Gamepad one, Gamepad two) {
        first = look(robot, "gamepad1", one, first);
        second = look(robot, "gamepad2", two, second);
    }

    private static int look(LodestarRobot robot, String name, Gamepad pad, int before) {
        if (pad == null) return before; // on a laptop there may be none
        int now = of(pad, before);
        if (now == before) return now;
        for (int i = 0; i < NAMES.length; i++) {
            boolean is = (now >> i & 1) != 0;
            if (is != ((before >> i & 1) != 0)) robot.pressed(name, NAMES[i], is);
        }
        return now;
    }

    private static int of(Gamepad g, int before) {
        return bit(g.a, 0) | bit(g.b, 1) | bit(g.x, 2) | bit(g.y, 3) | bit(g.left_bumper, 4) | bit(g.right_bumper, 5)
                | bit(isPressed(g.left_trigger, before, 6), 6) | bit(isPressed(g.right_trigger, before, 7), 7)
                | bit(g.dpad_up, 8) | bit(g.dpad_down, 9) | bit(g.dpad_left, 10) | bit(g.dpad_right, 11)
                | bit(g.left_stick_button, 12) | bit(g.right_stick_button, 13) | bit(g.back, 14) | bit(g.start, 15) | bit(g.guide, 16)
                | bit(g.touchpad, 17);
    }

    private static int bit(boolean pressed, int place) {
        return pressed ? 1 << place : 0;
    }

    private static boolean isPressed(float trigger, int before, int place) {
        return trigger > ((before >> place & 1) != 0 ? RELEASED : PRESSED);
    }
}
