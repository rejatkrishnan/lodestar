package io.github.rejatkrishnan.lodestar.push;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.concurrent.TimeUnit;
import org.gradle.api.GradleException;

/** Talks to a robot with Android's own tool for that, over a cable or the robot's Wi-Fi. */
class Adb {
    static final String APP = "com.qualcomm.ftcrobotcontroller";

    /** The name under which the app on the robot listens. */
    private static final String PUSHES = "io.github.rejatkrishnan.lodestar.push";

    /** With this number, the app says what it was made with. */
    private static final int HERE = 5;

    /** A Control Hub on its own Wi-Fi. */
    private static final String HUB = "192.168.43.1";
    private static final int PORT = 5555;

    private final File adb;
    private String robot;

    Adb(File adb) {
        if (!adb.isFile()) throw new GradleException("There is no " + adb + ". Android Studio brings it along: install \"Android SDK Platform-Tools\" in its SDK Manager.");
        this.adb = adb;
    }

    /** What the robot has said. */
    static final class Answer {
        final int code;
        final String text;

        Answer(int code, String text) {
            this.code = code;
            this.text = text;
        }
    }

    /** Runs adb. The answer is everything that it has written. */
    String run(long seconds, String... words) {
        List<String> all = new ArrayList<>();
        all.add(adb.getPath());
        if (robot != null) all.addAll(Arrays.asList("-s", robot));
        all.addAll(Arrays.asList(words));
        try {
            Process process = new ProcessBuilder(all).redirectErrorStream(true).start();
            process.getOutputStream().close();
            ByteArrayOutputStream out = new ByteArrayOutputStream();
            Thread reads = new Thread(() -> {
                try (InputStream in = process.getInputStream()) {
                    in.transferTo(out);
                } catch (IOException e) {
                    // The program has ended.
                }
            });
            reads.setDaemon(true);
            reads.start();
            if (!process.waitFor(seconds, TimeUnit.SECONDS)) {
                process.destroyForcibly();
                throw new GradleException("The robot does not answer. Check its cable or the Wi-Fi, and push again.");
            }
            reads.join(500); // adb may have left a server behind that holds on to its output
            return out.toString(StandardCharsets.UTF_8);
        } catch (IOException e) {
            throw new GradleException("Could not run " + adb + ": " + e.getMessage(), e);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            throw new GradleException("Stopped.");
        }
    }

    /** Finds the robot among everything that is connected with this laptop. */
    void findRobot() {
        robot = null;
        List<String> others = new ArrayList<>();
        if (find(others)) return;
        if (isThere(HUB, PORT)) {
            run(10, "connect", HUB + ":" + PORT);
            if (find(others)) return;
        }
        throw new GradleException("There is no robot. Connect the laptop with the Control Hub's USB-C port or join its Wi-Fi, switch it on, and push again."
                + (others.isEmpty() ? "" : " Connected, but without FIRST's Robot Controller app: " + String.join(", ", others) + "."));
    }

    private boolean find(List<String> others) {
        robot = null;
        others.clear();
        for (String line : run(20, "devices", "-l").split("\\R")) {
            String[] words = line.trim().split("\\s+");
            if (words.length < 2) continue;
            String name = words[0];
            for (String word : words) if (word.startsWith("model:")) name = word.substring(6).replace('_', ' ');
            if (words[1].equals("unauthorized")) others.add(name + " (allow USB debugging on its screen)");
            if (!words[1].equals("device")) continue;
            robot = words[0];
            if (parts() != null || run(20, "shell", "pm", "path", APP).contains("package:")) return true;
            others.add(name);
            robot = null;
        }
        return false;
    }

    boolean isThere(String host, int port) {
        try (Socket socket = new Socket()) {
            socket.connect(new InetSocketAddress(host, port), 700);
            return true;
        } catch (IOException e) {
            return false;
        }
    }

    /** Asks the app on the robot what it was made with. Null if there is no app that knows Lodestar's way of pushing. */
    String parts() {
        Answer answer = ask(new byte[0]);
        return answer == null || answer.code != HERE ? null : answer.text;
    }

    /** Sends the app on the robot a file with code, and waits for its answer. */
    Answer send(byte[] file) {
        Answer answer = ask(file);
        if (answer == null) throw new GradleException("The robot has gone away before your code was there. Check its cable or the Wi-Fi, and push again.");
        return answer;
    }

    /** Says something to the app, the way that PushedCode in the library explains. Null if nobody answers. */
    private Answer ask(byte[] file) {
        String port;
        try (ServerSocket free = new ServerSocket(0, 1, InetAddress.getLoopbackAddress())) {
            port = "tcp:" + free.getLocalPort();
        } catch (IOException e) {
            throw new GradleException("Your laptop has no free port: " + e.getMessage(), e);
        }
        String says = run(20, "forward", port, "localabstract:" + PUSHES).trim();
        if (says.contains("error")) throw new GradleException("Could not reach the app on the robot: " + says);
        try (Socket app = new Socket()) {
            app.connect(new InetSocketAddress(InetAddress.getLoopbackAddress(), Integer.parseInt(port.substring(4))), 5000);
            app.setSoTimeout(60000);
            OutputStream out = app.getOutputStream();
            out.write((file.length + "\n").getBytes(StandardCharsets.UTF_8));
            out.write(file);
            out.flush();
            return answer(new String(app.getInputStream().readAllBytes(), StandardCharsets.UTF_8));
        } catch (IOException e) {
            return null; // if no app listens there, adb hangs up
        } finally {
            run(20, "forward", "--remove", port);
        }
    }

    static Answer answer(String says) {
        int end = says.indexOf('\n');
        if (end < 1 || !says.substring(0, end).matches("\\d{1,4}")) return null;
        return new Answer(Integer.parseInt(says.substring(0, end)), says.substring(end + 1));
    }

    boolean isRunning() {
        return !run(20, "shell", "pidof", APP).trim().isEmpty();
    }

    /** Whether the app on the robot comes from a build with this plugin. The names of all files in an app are at its end, and they can be read. */
    boolean canTakePushes() {
        String count = run(30, "shell", "tail -c 1000000 $(pm path " + APP + " | cut -d: -f2) | grep -c " + PartsTask.FILE).trim();
        return count.matches("[1-9]\\d*");
    }

    /** Installs the whole app. */
    void install(File apk) {
        String says = run(600, "install", "-r", "-d", "-t", apk.getPath());
        if (!says.contains("Success")) {
            throw new GradleException("The app could not be installed: " + says.trim() + "\nTry \"Run\" for TeamCode in Android Studio. It can say more about this.");
        }
    }

    void startApp() {
        run(30, "shell", "monkey", "-p", APP, "-c", "android.intent.category.LAUNCHER", "1");
    }
}
