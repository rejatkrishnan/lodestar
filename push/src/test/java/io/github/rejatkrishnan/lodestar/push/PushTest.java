package io.github.rejatkrishnan.lodestar.push;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertThrows;

import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import org.gradle.api.GradleException;
import org.junit.Before;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

/** Somebody pushes to all kinds of robots. */
public class PushTest {
    private static final byte[] CODE = {1, 2, 3, '\n', 0, -1};

    @Rule
    public final TemporaryFolder laptop = new TemporaryFolder();

    private final List<String> says = new ArrayList<>();
    private PretendRobot robot;

    @Before
    public void thereIsARobot() throws IOException {
        robot = new PretendRobot(laptop.newFile("adb"));
    }

    private void push(String parts) throws IOException {
        new Push(robot, says::add).push(parts, () -> CODE, new File("TeamCode-debug.apk"));
    }

    private String fails() {
        return assertThrows(GradleException.class, () -> push("libraries 1")).getMessage();
    }

    @Test
    public void onlyTheCodeIfItFits() throws IOException {
        push("libraries 1");
        assertEquals("[push]", robot.happened.toString());
        assertArrayEquals(CODE, robot.got);
        assertEquals("[Your code is on the robot.]", says.toString());

        robot.answer = "2\n\"Drive\" is running. Your code comes in as soon as it stops.";
        push("libraries 1");
        assertEquals("\"Drive\" is running. Your code comes in as soon as it stops.", says.get(1));
    }

    @Test
    public void theWholeAppIfALibraryIsNew() throws IOException {
        push("libraries 2");
        assertEquals("[install, start]", robot.happened.toString());
        assertEquals("The app on the robot has other libraries, settings or sensor drivers than your project. So the whole app goes on the robot now, which takes"
                + " longer. The next push is quick again.", says.get(0));
        assertEquals("The app is on the robot, with your code.", says.get(1));
        push("libraries 2");
        assertEquals("[install, start, push]", robot.happened.toString());
    }

    @Test
    public void theWholeAppIfTheOneThatIsThereIsTooOld() throws IOException {
        robot.knowsPushes = false;
        push("libraries 2");
        assertEquals("[install, start]", robot.happened.toString());
        assertEquals("The app on the robot does not know this way of pushing yet. So the whole app goes on the robot now, which takes longer. The next push"
                + " is quick again.", says.get(0));
    }

    /** It would be of no use to start such an app and to wait for its answer. */
    @Test
    public void doesNotWaitForAnAppThatNeverAnswers() throws IOException {
        robot.knowsPushes = robot.isRunning = false;
        push("libraries 2");
        assertEquals("[install, start]", robot.happened.toString());

        robot.happened.clear();
        robot.isSilent = true; // it runs, but it doesn't listen
        push("libraries 2");
        assertEquals("[install, start]", robot.happened.toString());

        robot.happened.clear();
        robot.here = "4\n"; // something is wrong with it
        push("libraries 2");
        assertEquals("[install, start]", robot.happened.toString());
    }

    @Test
    public void saysWhyTheAppCanNotBeInstalled() {
        robot.parts = "libraries 0";
        robot.canInstall = false;
        assertEquals("The app could not be installed: Performing Streamed Install\nadb: failed to install: Failure [INSTALL_FAILED_INSUFFICIENT_STORAGE]\n"
                + "Try \"Run\" for TeamCode in Android Studio. It can say more about this.", fails());
        assertEquals("[install]", robot.happened.toString());
    }

    @Test
    public void theRobotSaysThatItNeedsTheApp() throws IOException {
        robot.answer = "3\nNo.";
        push("libraries 1");
        assertEquals("[push, install, start]", robot.happened.toString());
    }

    @Test
    public void startsTheAppIfItIsNotRunning() throws IOException {
        robot.isRunning = false;
        push("libraries 1");
        assertEquals("[start, push]", robot.happened.toString());
        assertEquals("[The robot's app is not running, so I start it., Your code is on the robot.]", says.toString());
    }

    @Test
    public void saysWhatIsWrong() {
        robot.answer = "4\nThe robot can't use this code.";
        assertEquals("The robot can't use this code.", fails());
        robot.answer = "17\n";
        assertEquals("The robot has answered something unknown: 17", fails());
        robot.answer = "";
        assertEquals("The robot has gone away before your code was there. Check its cable or the Wi-Fi, and push again.", fails());
    }

    @Test
    public void joinsTheRobotOverWifi() throws IOException {
        robot.connected = "";
        robot.hasWifi = true;
        push("libraries 1");
        assertEquals("[connect 192.168.43.1:5555, push]", robot.happened.toString());
    }

    @Test
    public void saysThatThereIsNoRobot() {
        robot.connected = "";
        String none = "There is no robot. Connect the laptop with the Control Hub's USB-C port or join its Wi-Fi, switch it on, and push again.";
        assertEquals(none, fails());
        robot.connected = "R58M123ABC             device usb:1-2 product:x model:Pixel_7 device:y\nABC123                 unauthorized usb:1-3\n";
        robot.hasTheApp = false;
        robot.knowsPushes = false;
        assertEquals(none + " Connected, but without FIRST's Robot Controller app: Pixel 7, ABC123 (allow USB debugging on its screen).", fails());
        assertNull(robot.got);
    }
}
