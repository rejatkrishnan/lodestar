package io.github.rejatkrishnan.lodestar.push;

import static org.junit.Assert.assertEquals;

import com.qualcomm.robotcore.hardware.configuration.annotations.I2cDeviceType;
import java.io.IOException;
import java.io.InputStream;
import java.util.Map;
import java.util.TreeMap;
import java.util.function.IntSupplier;
import org.junit.Test;

/** Which of a team's classes have to come from the app. */
public class AppClassesTest {
    @I2cDeviceType
    static class Sensor {
        final Registers registers = new Registers();

        static class Mode {}
    }

    static class Registers {
        final int[] all = Addresses.ALL;
    }

    static class Addresses {
        static final int[] ALL = {1, 2, 3};

        // Java counts both of these twice when it numbers what is in a class.
        long serial = 123456789012L;
        double volts = 3.3;
    }

    /** Uses the driver, but the app doesn't look for it. */
    static class Robot {
        final Sensor sensor = new Sensor();
        final IntSupplier first = () -> sensor.registers.all[0];
    }

    private final Map<String, byte[]> team = new TreeMap<>();

    /** The class gets this name, because the package tells whose it is. */
    private void add(String name, Class<?> its) throws IOException {
        try (InputStream in = AppClassesTest.class.getResourceAsStream(its.getName().substring(its.getName().lastIndexOf('.') + 1) + ".class")) {
            team.put(name, in.readAllBytes());
        }
    }

    private void add(Class<?>... all) throws IOException {
        for (Class<?> each : all) add(each.getName().replace('.', '/'), each);
    }

    @Test
    public void aDriverAndEverythingThatItUses() throws IOException {
        add(Sensor.class, Sensor.Mode.class, Registers.class, Addresses.class, Robot.class);
        String here = "io/github/rejatkrishnan/lodestar/push/AppClassesTest$";
        assertEquals("[" + here + "Addresses, " + here + "Registers, " + here + "Sensor, " + here + "Sensor$Mode]", AppClasses.in(team, false).toString());
    }

    /** The app looks for a driver, and what is inside of it goes along even if nothing in the driver names it. */
    @Test
    public void whatIsInsideOfADriver() throws IOException {
        add("com/example/Driver", Sensor.class);
        add("com/example/Driver$Thing", Addresses.class);
        add("com/example/Driver2", Addresses.class);
        assertEquals("[com/example/Driver, com/example/Driver$Thing]", AppClasses.in(team, false).toString());
    }

    @Test
    public void whatFitsToTheRestOfTheApp() throws IOException {
        add("com/example/sounds/R$raw", Addresses.class);
        assertEquals("[com/example/sounds/R$raw]", AppClasses.in(team, false).toString());
        team.clear();
        add("org/firstinspires/ftc/teamcode/R$string", Addresses.class);
        add("org/firstinspires/ftc/teamcode/R", Addresses.class);
        add("org/firstinspires/ftc/teamcode/Robot", Addresses.class);
        add("org/firstinspires/ftc/teamcode/Roller$Kind", Addresses.class);
        add("com/qualcomm/hardware/lynx/Quicker", Addresses.class);
        add("com/example/Arm", Addresses.class);
        assertEquals("[com/qualcomm/hardware/lynx/Quicker, org/firstinspires/ftc/teamcode/R, org/firstinspires/ftc/teamcode/R$string]",
                AppClasses.in(team, false).toString());
    }

    /** Sloth only takes in what is in the package that FIRST has made for teams. */
    @Test
    public void whatSlothLeavesAlone() throws IOException {
        add("org/firstinspires/ftc/teamcode/Robot", Addresses.class);
        add("com/example/Arm", Addresses.class);
        assertEquals("[]", AppClasses.in(team, false).toString());
        assertEquals("[com/example/Arm]", AppClasses.in(team, true).toString());
    }
}
