package io.github.rejatkrishnan.lodestar.ftc;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.GoBildaOdometryPods;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import java.io.ByteArrayInputStream;
import java.lang.reflect.InvocationTargetException;
import java.lang.reflect.Method;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import javax.xml.parsers.DocumentBuilderFactory;
import org.w3c.dom.Element;
import org.w3c.dom.Node;

/** A program as FIRST's Blocks editor saves it. This does what its blocks say, with those kinds of blocks that the ready-made programs have. */
final class SavedProgram {
    private final Element main;
    private final LinearOpMode opMode;
    private final Runnable round;

    /**
     * @param saved what is in the file
     * @param round is called whenever the program asks whether it still runs
     */
    SavedProgram(String saved, LinearOpMode opMode, Runnable round) throws Exception {
        byte[] blocks = saved.substring(0, saved.indexOf("</xml>") + 6).getBytes(StandardCharsets.UTF_8); // behind it is what kind of program it is
        main = DocumentBuilderFactory.newInstance().newDocumentBuilder().parse(new ByteArrayInputStream(blocks)).getDocumentElement();
        this.opMode = opMode;
        this.round = round;
    }

    void run() {
        for (Element block : parts(main, "block")) if (text(block, "NAME").equals("runOpMode")) all(part(block, "statement", "STACK"));
    }

    /** One block after another. */
    private void all(Element from) {
        for (Element holder = from; holder != null; ) {
            Element block = parts(holder, "block").get(0);
            does(block);
            holder = part(block, "next", "");
        }
    }

    private Object does(Element block) {
        String type = block.getAttribute("type");
        switch (type) {
            case "comment": return null;
            case "math_number": return Double.parseDouble(text(block, "NUM"));
            case "text": return text(block, "TEXT");
            case "logic_boolean": return text(block, "BOOL").equals("TRUE");
            case "logic_ternary": return value(block, (Boolean) value(block, "IF") ? "THEN" : "ELSE");
            case "controls_if":
                if (part(block, "statement", "DO1") != null || part(block, "statement", "ELSE") != null) throw new AssertionError("else");
                if ((Boolean) value(block, "IF0")) all(part(block, "statement", "DO0"));
                return null;
            case "controls_whileUntil":
                while ((Boolean) value(block, "BOOL") == text(block, "MODE").equals("WHILE")) all(part(block, "statement", "DO"));
                return null;
            case "linearOpMode_opModeIsActive":
                round.run();
                return opMode.opModeIsActive();
            case "gamepad_getProperty_Boolean": return isPressed(opMode.gamepad1, text(block, "PROP"));
            case "goBildaPinpoint_typedEnum_goBildaOdometryPods": return GoBildaOdometryPods.valueOf(text(block, "ODOMETRY_PODS"));
            case "telemetry_addTextData": return opMode.telemetry.addData((String) value(block, "KEY"), value(block, "TEXT"));
            case "telemetry_update": return opMode.telemetry.update();
            case "misc_callJava_noReturn":
            case "misc_callJava_return": return call(block);
            default: throw new AssertionError("Nobody has said yet what this block does: " + type);
        }
    }

    private static boolean isPressed(Gamepad gamepad, String button) {
        switch (button) {
            case "X": return gamepad.x;
            case "Y": return gamepad.y;
            case "Back": return gamepad.back;
            case "LeftBumper": return gamepad.left_bumper;
            default: throw new AssertionError("Nobody has said yet where this button is: " + button);
        }
    }

    /** FIRST's app finds the method of a block by this text, too. */
    private Object call(Element block) {
        String wanted = parts(block, "mutation").get(0).getAttribute("methodLookupString"), itsClass = wanted.substring(0, wanted.indexOf(' '));
        try {
            for (Method each : Class.forName(itsClass).getMethods()) {
                StringBuilder types = new StringBuilder();
                for (Class<?> type : each.getParameterTypes()) types.append(types.length() > 0 ? "," : "").append(type.getName());
                if (!wanted.equals(itsClass + ' ' + each.getName() + '(' + types + ") " + each.getReturnType().getName())) continue;
                Object[] with = new Object[each.getParameterTypes().length];
                with[0] = opMode;
                for (int i = 1; i < with.length; i++) with[i] = value(block, "ARG" + i);
                return each.invoke(null, with);
            }
        } catch (InvocationTargetException e) {
            throw new AssertionError(wanted + ": " + e.getCause().getMessage(), e.getCause());
        } catch (ReflectiveOperationException e) {
            throw new AssertionError(wanted, e);
        }
        throw new AssertionError("Lodestar has no such block: " + wanted);
    }

    // ---- The file ---------------------------------------------------------------------------------------------------

    /** What is plugged in there. A shadow is what was there from the beginning. */
    private Object value(Element block, String name) {
        Element holder = part(block, "value", name);
        List<Element> own = parts(holder, "block");
        return does(own.isEmpty() ? parts(holder, "shadow").get(0) : own.get(0));
    }

    private static String text(Element block, String field) {
        return part(block, "field", field).getTextContent();
    }

    private static Element part(Element of, String kind, String name) {
        for (Element each : parts(of, kind)) if (each.getAttribute("name").equals(name)) return each;
        return null;
    }

    private static List<Element> parts(Element of, String kind) {
        List<Element> all = new ArrayList<>();
        for (Node each = of.getFirstChild(); each != null; each = each.getNextSibling()) if (each.getNodeName().equals(kind)) all.add((Element) each);
        return all;
    }
}
